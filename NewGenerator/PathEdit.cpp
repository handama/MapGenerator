#include "PathCurve.h"
#include "ElevatedBridge.h"
#include "GroundBridge.h"
#include "TerrainRules/BoundaryWindows.h"
#include "../MapGenerator/MapGenBridgeTiles.h"
#include "JunctionPlan.h"
#include "MapFile.h"
#include "CurveConnections.h"
#include "ContourSolver.h"
#include "WaterPlan.h"
#include "RampPlan.h"

#include <algorithm>
#include <fstream>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>

namespace NewGenerator
{
std::vector<PathStamp> PathGraph::FixedNodes(std::size_t firstSection) const
{
    std::vector<PathStamp> nodes;
    for (const auto& path : Sections().subspan(firstSection)) for (int i=0; i<2; ++i) {
        const auto& end=path.Ends()[i];
        if (!end.fixed) continue;
        const auto id=path.nodes_[i];
        const auto existing=std::ranges::find(nodes,id,&PathStamp::node);
        if (existing==nodes.end()) nodes.push_back({id,end.fixed,end.Origin(),end.Datum(path.EndLevel(i))});
        else if (existing->shape!=end.fixed || existing->origin!=end.Origin() || existing->level!=end.Datum(path.EndLevel(i)))
            throw std::runtime_error("inconsistent path fixture identity at node "+std::to_string(id)
                +" ("+std::to_string(end.Origin().x)+","+std::to_string(end.Origin().y)
                +") datum "+std::to_string(existing->level)+" and "+std::to_string(end.Datum(path.EndLevel(i))));
    }
    return nodes;
}

namespace
{
bool ExcludedBy(const PathCurve& path,Point at)
{
    return std::ranges::find(path.Excluded(),at)!=path.Excluded().end();
}

template<class Test>
bool CheckMouth(const MapDomain& domain,CliffPort socket,int width,Test test)
{
    if (!domain.Contains(socket.cell)) return false;
    bool valid=true;
    VisitCrossSection(socket.cell,GridStep(socket.facing),width,[&](Point at) {
        if (domain.Contains(at)) valid=valid && test(at);
    });
    return valid;
}

struct JointArm {
    const PathCurve& path;
    CliffPort ray;
    int boundEnd=-1;
};

// The contact lies on the ordinary side of a seam. A native mouth can
// turn into that station as long as it points along the retained leg.
bool AlongLeg(Point mouth,Point leg)
{
    return mouth.x*leg.x+mouth.y*leg.y>0;
}

std::vector<std::size_t> MatchPorts(const PathFixture& shape,std::span<const JointArm> arms)
{
    if (shape.ports.size()!=arms.size()) return {};
    std::vector<std::size_t> ports;
    for (const auto& arm : arms) {
        const auto family=arm.path.Profile().family;
        auto it=std::ranges::find_if(shape.ports,[&](const PathMouth& mouth) {
            return mouth.family==family && mouth.seam.facing==arm.ray.facing;
        });
        if (it==shape.ports.end() && arm.boundEnd<0 && !arm.path.Guide().empty())
            it=std::ranges::find_if(shape.ports,[&](const PathMouth& mouth) {
                return mouth.family==family && AlongLeg(GridStep(mouth.seam.facing),GridStep(arm.ray.facing));
            });
        if (it==shape.ports.end()) return {};
        const auto index=static_cast<std::size_t>(it-shape.ports.begin());
        if (std::ranges::find(ports,index)!=ports.end()) return {};
        ports.push_back(index);
    }
    return ports;
}

// All rays are translated by their individual native offsets before
// intersecting. A retained mouth instead fixes the translation exactly.
std::optional<Point> JointOrigin(const PathFixture& shape,std::span<const std::size_t> ports,
    std::span<const JointArm> arms)
{
    const auto& first=arms.front();
    if (first.boundEnd>=0)
        return first.path.Ends()[first.boundEnd].terminal-shape.ports[ports.front()].seam.cell;
    const auto base=first.ray.cell-Across(shape.ports[ports.front()].seam).cell;
    const auto along=GridStep(first.ray.facing^2);
    for (std::size_t i=1; i<arms.size(); ++i) {
        const auto end=arms[i].ray;
        const auto ray=end.cell-Across(shape.ports[ports[i]].seam).cell;
        if (const auto legs=GridLegLengths(base,along,ray,GridStep(end.facing)))
            return base+Point{legs->first*along.x,legs->first*along.y};
    }
    return {};
}

std::vector<PathEnd> BindMouths(const PathFixture& shape,std::span<const JointArm> arms)
{
    const auto ports=MatchPorts(shape,arms);
    if (ports.empty()) return {};
    const auto position=JointOrigin(shape,ports,arms);
    if (!position) return {};
    const auto origin=*position;
    std::vector<PathEnd> joins;
    for (auto index : ports) {
        const auto mouth=At(shape.ports[index].seam,origin);
        const auto& arm=arms[joins.size()];
        if (arm.boundEnd>=0 && arm.path.Ends()[arm.boundEnd].Mouth()!=mouth) return {};
        joins.push_back({mouth.cell,Across(mouth),&shape,index});
    }
    return joins;
}

JointArm LocalRay(const PathCurve& path,int at,int sign)
{
    const auto guide=path.Guide();
    const auto delta=guide[at+sign]-guide[at];
    for (int face=0; face<8; ++face)
        if (GridStep(face)==delta) return {path,{guide[at],face,CliffPort::Center}};
    throw std::logic_error("non-unit joint ray");
}

// Two existing routes name their contact. For a new arm the original
// rays define the corner being replaced. If they do not intersect, project
// the arm onto the actual guide (which can have a transverse leg).
std::array<JointArm,2> IncidentArms(const PathCurve& path,std::optional<Point> at,const PathCurve* arm=nullptr)
{
    const auto line=path.Guide();
    const auto a=path.Entry(),b=path.Exit();
    if (!at && arm && !GridLegLengths(a.cell,GridStep(a.facing^2),b.cell,GridStep(b.facing)))
        if (auto station=path.Project(arm->Entry())) at=line[*station];
    if (at) {
        const int i=int(std::ranges::find(line,*at)-line.begin());
        if (i>0 && i+1<int(line.size())) return {LocalRay(path,i,-1),LocalRay(path,i,1)};
    }
    return {JointArm{path,path.Entry()},JointArm{path,path.Exit()}};
}

// Compare the original, independently projected junction with the existing
// one in actual TMP cells. A nearby ray alone says nothing about overlap.
std::optional<Point> JointOverlap(const MapDomain& domain,const PathCurve& original,const PathEnd& retained,
    const PathCurve& incoming,std::span<const PathFixture> fixtures)
{
    const auto legs=IncidentArms(original,{},&incoming);
    const std::array rays{legs[0],legs[1],JointArm{incoming,incoming.Entry()}};
    for (const auto& shape : fixtures) {
        const auto joins=BindMouths(shape,rays);
        if (joins.empty()) continue;
        const auto origin=joins.front().Origin();
        for (const auto& frame : shape.frames) {
            const auto at=origin+frame.offset;
            const auto& existing=retained.fixed->frames;
            if (domain.Contains(at) && std::ranges::find(existing,at-retained.Origin(),&CliffFrame::offset)!=existing.end())
                return at;
        }
    }
    return {};
}

std::optional<CurveCut> JointCut(const PathCurve& path,std::span<const PathEnd> joins)
{
    const auto guide=path.Guide();
    const auto cut=AnchorCurveInsertion(guide,joins[0].socket.cell,joins[1].socket.cell,false);
    if (!cut || cut->last<=cut->first+1) return {};
    if (!AlongLeg(GridStep(joins[0].socket.facing),guide[cut->first+1]-guide[cut->first])
        || !AlongLeg(GridStep(joins[1].socket.facing),guide[cut->last-1]-guide[cut->last])) return {};
    return CurveCut{cut->first+1,cut->last-1};
}

std::string CheckJoint(const MapDomain& domain,const FixedSpace& reserved,int level,
    std::span<const PathStamp> fixed,std::size_t node,
    std::span<const JointArm> arms,std::span<const PathEnd> joins,const PathEnd* remote)
{
    std::set<Point> taken;
    for (const auto& stamp : fixed) if (stamp.node!=node)
        for (const auto& frame : stamp.shape->frames) taken.insert(stamp.origin+frame.offset);
    if (remote && remote->fixed) for (const auto& frame : remote->fixed->frames) {
        const auto at=remote->Origin()+frame.offset;
        if (domain.Contains(at) && (!reserved.Free(at,level) || reserved.landings.contains(at) || !taken.insert(at).second)) return "occupied terminal";
    }
    const auto& joint=joins.front();
    for (const auto& frame : joint.fixed->frames) {
        const auto at=joint.Origin()+frame.offset;
        if (!domain.Contains(at)) continue;
        if (!reserved.Free(at,level) || reserved.landings.contains(at)) return "occupied junction";
        if (!taken.insert(at).second || std::ranges::any_of(arms,[&](const JointArm& arm) {
            return ExcludedBy(arm.path,at);
        })) return "occupied junction";
    }
    for (std::size_t i=0; i<arms.size(); ++i) {
        const auto& path=arms[i].path;
        if (!domain.Contains(joins[i].terminal) || !CheckMouth(domain,joins[i].socket,path.Profile().lanes,[&](Point at) {
            return reserved.Free(at,level) && !taken.contains(at) && !ExcludedBy(path,at);
        })) return "blocked arm "+std::to_string(i+1);
    }
    return {};
}
}

const PathCurve* PathGraph::Locate(std::size_t target,std::optional<Point> contact) const
{
    for (const auto& use : routes_.at(target)) {
        const auto& part=Part(use.section);
        const auto guide=part.Guide();
        if (!contact || std::ranges::find(guide,*contact)!=guide.end()) return &part;
    }
    return nullptr;
}

namespace
{
// A crossing cannot consume an earlier fixture. Carry the native contact
// and both sockets on each guide when projecting it out of the span.
FixtureId CrossingId(std::size_t a,std::size_t b)
{
    return {FixtureId::Crossing,std::min(a,b),std::max(a,b)};
}

FixedSpace CrossingSpace(const PathFixture& shape,Point origin,const std::set<Point>& footprint,
    int level)
{
    FixedSpace space;
    space.ReserveMouths(shape,origin);
    for (const auto& f : shape.frames) space.Occupy(origin+f.offset);
    std::vector<Point> apron;
    std::ranges::set_difference(footprint,space.body,std::back_inserter(apron));
    space.landings.Add(level,std::move(apron));
    return space;
}

struct Meeting {
    const PathCurve& carrier;
    Point at;
    CurveCut arm,crossing;
    std::set<Point> body,footprint;
    const PathFixture* shape=nullptr;
    Point origin{};
};

std::set<Point> JunctionFootprint(std::span<const PathEnd> ends,std::set<Point> cells)
{
    for (const auto& end : ends) {
        const auto& socket=end.socket;
        const auto& profile=*CliffRules::Material(end.Material());
        VisitCrossSection(socket.cell,GridStep(socket.facing),profile.lanes,[&](Point p){cells.insert(p);});
    }
    return cells;
}

std::optional<Meeting> CrossingFootprint(const PathCurve& line,const PathCurve& other,
    std::span<const PathFixture> fixtures)
{
    const auto a=other.Guide(),b=line.Guide();
    const auto it=std::ranges::find_if(b,[&](Point p) { return std::ranges::find(a,p)!=a.end(); });
    if (it==b.end() || line.Closed() || other.Closed()) return {};
    const auto at=*it;
    const auto i=int(std::ranges::find(a,at)-a.begin()),j=int(it-b.begin());
    if (!i || !j || i+1>=int(a.size()) || j+1>=int(b.size())) return {};
    const auto u=a[i+1]-at,v=b[j+1]-at;
    if (at-a[i-1]!=u || at-b[j-1]!=v || std::abs(u.x*v.y-u.y*v.x)!=1 || u.x*v.x+u.y*v.y) return {};
    const auto left=IncidentArms(other,at),right=IncidentArms(line,at);
    const std::array arms{left[0],left[1],right[0],right[1]};
    for (const auto& fixture : fixtures) {
        const auto ends=BindMouths(fixture,arms);
        if (ends.empty()) continue;
        const auto cut=JointCut(line,std::span(ends).last(2));
        const auto base=JointCut(other,ends);
        if (!cut || !base) continue;
        Meeting result{other,at,*cut,*base,{},{},&fixture,ends.front().Origin()};
        for (const auto& frame : fixture.frames) result.body.insert(ends.front().Origin()+frame.offset);
        result.footprint=JunctionFootprint(ends,result.body);
        return result;
    }
    return {};
}

// A maximal straight interval ends at a bend, a terminal or a fixed edge.
CurveCut StraightReach(std::span<const Point> g,CurveCut cut,Point step,const std::set<Point>& anchors)
{
    while (cut.first && !anchors.contains(g[cut.first]) && g[cut.first]-g[cut.first-1]==step) --cut.first;
    while (cut.last+1<int(g.size()) && !anchors.contains(g[cut.last]) && g[cut.last+1]-g[cut.last]==step) ++cut.last;
    return cut;
}

// Minimum socket-to-socket run for an actual change of level.
// On one plane the common editor can clear an intervening rim.
int LandingRun(const CliffRules& rules,const PathCurve& carrier,Point step,int dz)
{
    if (!dz) return 0;
    const auto dir=std::ranges::find(Direction,dz>0 ? Point{}-step : step);
    if (dir==Direction.end()) return 0;
    const auto& shape=rules.PathRamp(carrier.Profile().family,int(dir-Direction.begin()));
    const auto& ports=shape.passage->ports;
    const int rise=std::abs(ports.front().elevation-ports.back().elevation);
    return std::abs(dz)*shape.LandingDistance()/rise;
}

struct SharedReach {
    const PathCurve& host;
    FixedSpace occupied;
    struct Contact { CurveCut crossing; Point at; };
    std::vector<Contact> contacts{};
    std::map<Point,CurveCut> mouths{};
    std::array<std::optional<int>,2> approach{};

    void ReserveContacts(const auto& plane,std::span<const PathCurve> paths,
        const PathCurve& incoming,const CliffRules& rules)
    {
        for (const auto& path : paths) {
            if (path.Id()==host.Id() || path.Id()==incoming.Id()) continue;
            auto m=CrossingFootprint(path,host,rules.PathFixtures());
            if (!m) continue;
            occupied.Add(CrossingSpace(*m->shape,m->origin,m->footprint,plane(host,m->at)));
            contacts.push_back({m->crossing,m->at});
        }
        std::ranges::sort(contacts,{},[](const auto& m){return m.crossing.first;});
    }

    // Aim for the first dry bank beyond each span, allowing the native
    // approach and descent. These are preferences for the ordinary
    // projection. A short bank remains eligible for an extended support.
    void AimAtBanks(const HeightField& ground,const CliffRules& rules,std::span<const PathIntersection> hits,
        Point at,Point axis,int pivot)
    {
        const auto center=std::ranges::find(host.Guide(),at)-host.Guide().begin();
        const bool paved=host.Profile().family==BoundaryFamily::Highway;
        for (const auto& h : hits) {
            const bool back=h.station<=std::size_t(center);
            if (!(back ? h.toOwner && !h.fromOwner : h.fromOwner && !h.toOwner)) continue;
            const auto land=back ? h.from : h.to;
            const auto d=land-at;
            const int offset=d.x*axis.x+d.y*axis.y;
            if (!offset || std::abs(offset)!=std::abs(std::ptrdiff_t(h.station)-center-(back ? 1 : 0))) continue;
            const int change=ground.Level(land)-ground.Level(at);
            const int run=(change ? BridgeSpan::HeadDepth-1 : 0)+MapGenBridgeTiles::HighApproachDepth[paved]
                +LandingRun(rules,host,h.to-h.from,back ? -change : change);
            auto& goal=approach[offset>0];
            const int cut=pivot+offset+(offset>0 ? run : -run);
            if (!goal || std::abs(cut-pivot)<std::abs(*goal-pivot)) goal=cut;
        }
    }

    bool FitsBetween(const HeightField& ground,const CliffRules& rules,CurveCut cut,Point at,bool movable) const
    {
        const auto guide=host.Guide();
        const auto next=std::ranges::lower_bound(contacts,cut.first,{},[](const auto& m){return m.crossing.first;});
        const auto fits=[&](const Contact& other,bool before) {
            const auto a=before ? other.crossing : cut;
            const auto b=before ? cut : other.crossing;
            // A moving fork can leave room for the existing grade. Two
            // automatic contacts already anchored to bends own no fixed
            // elevation: FlatPassages resolves their common support.
            const int dz=movable ? ground.Level(at)-ground.Level(other.at) : 0;
            return b.first-a.last-2>=LandingRun(rules,host,guide[a.first]-guide[a.first-1],before ? dz : -dz);
        };
        return (next==contacts.end() || fits(*next,false)) && (next==contacts.begin() || fits(next[-1],true));
    }
};

// The outside turn stays on the incoming guide. At the other end of
// the transverse leg, use the actual three mouths instead of a turn.
std::optional<CurveCut> JoinCut(const HeightField& ground,const CurveRegionValues& wet,const CliffRules& rules,
    const SharedReach& reach,const PathCurve& incoming,Point at,Point from,bool movable)
{
    const auto& host=reach.host;
    const auto guide=host.Guide();
    const int i=int(std::ranges::find(guide,at)-guide.begin());
    if (!i || i+1>=int(guide.size())) return {};
    const Point arm{(from.x>at.x)-(from.x<at.x),(from.y>at.y)-(from.y<at.y)};
    const auto face=int(std::ranges::find(Direction,arm)-Direction.begin());
    if (face==int(Direction.size())) return {};
    const std::array rays{LocalRay(host,i,-1),LocalRay(host,i,1),JointArm{incoming,{at,face,CliffPort::Center}}};
    const auto dry=[&](Point p){ return ground.Contains(p) && (wet.empty() || !wet[ground.Index(p)]); };
    for (const auto& fixture : rules.PathFixtures()) {
        const auto ends=BindMouths(fixture,rays);
        if (ends.empty()) continue;
        const auto cut=JointCut(host,ends);
        if (!cut || !reach.FitsBetween(ground,rules,*cut,at,movable)) continue;
        const auto lateral=ends[2].socket.cell-at;
        if (lateral.x*arm.y!=lateral.y*arm.x || !AlongLeg(arm,from-ends[2].socket.cell)) continue;
        if (!CheckJoint(ground,reach.occupied,ground.Level(at),{},0,rays,ends,nullptr).empty()) continue;
        const auto origin=ends[0].Origin();
        if (!std::ranges::all_of(fixture.frames,[&](const auto& f){return dry(origin+f.offset);})) continue;
        bool clear=true;
        for (std::size_t k=0; k<ends.size(); ++k)
            if (!CheckMouth(ground,ends[k].socket,rays[k].path.Profile().lanes,dry)) clear=false;
        if (clear) return cut;
    }
    return {};
}

}


const PathGraph::ContactSpace* PathGraph::Site(std::size_t a,std::size_t b) const
{
    const auto it=sites_.find(std::minmax(a,b));
    return it==sites_.end() ? nullptr : &it->second;
}

std::optional<PathGraph::ContactSpace> PathGraph::ContactOf(const PathCurve& line,const PathCurve& other,
    std::span<const PathFixture> fixtures) const
{
    if (const auto* site=Site(line.source_,other.source_)) return *site;
    auto m=CrossingFootprint(line,other,fixtures);
    if (!m) return {};
    return ContactSpace{m->at,m->origin,m->shape,std::move(m->footprint)};
}

static std::vector<PathEnd> BranchMouths(const HeightField& domain,const CliffRules& rules,
    const std::array<JointArm,3>& rays)
{
    const int level=domain.Level(rays.front().ray.cell);
    for (const auto& shape : rules.PathFixtures()) {
        auto joins=BindMouths(shape,rays);
        if (!joins.empty() && JointCut(rays.front().path,joins)
            && CheckJoint(domain,domain.fixtures.Established(),level,{},0,rays,joins,nullptr).empty())
            return joins;
    }
    return {};
}

std::set<Point> PathGraph::BranchFootprint(const HeightField& domain,const CliffRules& rules,
    std::size_t trunk,std::size_t branch,Point at,int sign) const
{
    const auto arms=IncidentArms(Part(trunk),at);
    const auto& side=Part(branch);
    const auto line=side.Guide();
    const int station=int(std::ranges::find(line,at)-line.begin());
    const auto ends=BranchMouths(domain,rules,{arms[0],arms[1],LocalRay(side,station,sign)});
    if (ends.empty()) return {};
    std::set<Point> body;
    for (const auto& f : ends.front().fixed->frames) body.insert(ends.front().Origin()+f.offset);
    return JunctionFootprint(ends,std::move(body));
}

// Build the remaining demand graph once. Both sides of every removed
// link end at an existing vertex. Bind only the arms which still exist.
void PathGraph::RetainLinks(const HeightField& domain,const CliffRules& rules,
    const std::map<std::size_t,std::vector<CurveCut>>& intervals,const std::filesystem::path& directory)
{
    struct Arm { std::size_t route; int at,end,room; };
    struct Binding { PathEnd tip; int station,level; std::size_t node; };
    std::map<Point,std::vector<Arm>> terminals;
    std::map<std::size_t,std::vector<CurveCut>> runs;
    for (const auto& path : sections_) {
        const auto guide=path.Guide();
        const auto change=intervals.find(path.Id());
        auto& parts=runs[path.Id()];
        if (change==intervals.end()) parts.push_back({0,int(guide.size())-1});
        else parts=change->second;
        for (auto cut : parts) {
            if (cut.first) terminals.try_emplace(guide[cut.first]);
            if (cut.last+1<int(guide.size())) terminals.try_emplace(guide[cut.last]);
        }
    }
    for (const auto& [id,parts] : runs) {
        if (!districts_.contains(id) || !districts_.at(id).straight) continue;
        const auto guide=Part(id).Guide();
        for (auto cut : parts) for (int at=cut.first; at<=cut.last; ++at) {
            auto it=terminals.find(guide[at]);
            if (it==terminals.end()) continue;
            auto& arms=it->second;
            if (at>cut.first && at<cut.last) {
                arms.insert(arms.begin(),{{id,at,1,at-cut.first},{id,at,0,cut.last-at}});
            } else arms.push_back({id,at,int(at==cut.last),cut.last-cut.first});
        }
    }
    std::ofstream log;
    if (!directory.empty()) {
        log.open(directory/"retained-links.tsv");
        log<<"original\tsection\tfirst\tlast\tstart-node\tend-node\tstart-kind\tend-kind\n";
    }
    std::map<std::size_t,std::map<int,std::array<std::optional<Binding>,2>>> seats;
    auto next=nextNode_;
    for (auto& [at,arms] : terminals) {
        const auto ray=[&](const Arm& arm){return LocalRay(Part(arm.route),arm.at,arm.end ? -1 : 1);};
        const auto bind=[&](const Arm& arm,PathEnd end,int level,std::size_t id) {
            const auto guide=Part(arm.route).Guide();
            const auto socket=std::ranges::find(guide,end.socket.cell);
            if (socket==guide.end()) throw std::logic_error("terminal "+std::to_string(arm.route)+" socket at ("+
                std::to_string(end.socket.cell.x)+","+std::to_string(end.socket.cell.y)+") not on its original axis near ("+
                std::to_string(at.x)+","+std::to_string(at.y)+")");
            seats[arm.route][arm.at][arm.end]=Binding{end,int(socket-guide.begin()),level,id};
        };
        const bool through=arms.size()==3;
        if (through) {
            const std::array rays{ray(arms[0]),ray(arms[1]),ray(arms[2])};
            const auto joins=BranchMouths(domain,rules,rays);
            if (!joins.empty()) {
                for (int i=0; i<3; ++i) bind(arms[i],joins[i],domain.Level(at),next);
                ++next;
                continue;
            }
        }

        // If there is no native combination, nothing is connected by
        // proximity. Each terminal owns one real end and one socket.
        // Independent stops share no socket. Seat the shorter arm
        // first so a longer one can give way along its own guide.
        if (!through) std::ranges::stable_sort(arms,{},&Arm::room);
        FixturePlanes taken;
        if (through) {
            const auto trunk=ray(arms.front());
            std::vector<Point> row;
            for (auto p : rules.CrossSection(trunk.path.Profile().family,GridStep(trunk.ray.facing)))
                row.push_back(at+p);
            taken.Add(domain.Level(at),std::move(row));
        }
        for (std::size_t i=through ? 2 : 0; i<arms.size(); ++i) {
            const auto& arm=arms[i];
            const auto leg=ray(arm);
            const auto step=GridStep(leg.ray.facing);
            std::optional<int> gap;
            if (arms.size()>1) {
                gap=-1;
                for (auto [p,z] : taken.Cells()) {
                    const auto d=p-at;
                    *gap=std::max(*gap,d.x*step.x+d.y*step.y);
                }
            }
            using Seat=std::pair<PathEnd,int>;
            std::optional<Seat> shared;
            const auto seat=[&](int offset) -> std::optional<Seat> {
                auto end=PathEnd::Stop(domain,rules.PathFixtures(),leg.path.Profile().family,leg.ray,
                    [&](Point p){return !domain.fixtures.Established().Blocks(p);},
                    gap ? std::optional<int>(*gap+offset) : gap);
                if (!end || !domain.Contains(end->GroundContact())) return {};
                const auto level=domain.Level(end->GroundContact());
                const auto rise=ProfileFor(BoundaryFamily::Cliff).heightStep;
                const auto fits=[&](int datum) {
                    for (auto [p,z] : taken.Cells()) for (const auto& frame : end->fixed->frames) {
                        const int n=FixturePlanes::InteriorEdges(p,end->Origin()+frame.offset);
                        if (std::abs(z-datum-frame.elevation)>n*rise) return false;
                    }
                    return true;
                };
                if (fits(level)) return Seat{*end,level};
                // A short surviving arm may have no room for a divider.
                // Keep both stops on the existing face in that case.
                if (!offset) for (const auto& part : taken.Parts()) if (fits(part.datum)) {
                    shared.emplace(*end,part.datum);
                    break;
                }
                return {};
            };
            std::array shifts{CurveCut{0,0}};
            const bool separate=TrySeparateCurveIntervals(shifts,gap ? arm.room : 1,
                [&](std::size_t,CurveCut cut){return seat(cut.first).has_value();});
            if (!separate && !shared)
                throw std::runtime_error(SpaceConflict{at,"no available native road end"}.Describe());
            const auto [end,level]=separate ? *seat(shifts.front().first) : *shared;
            taken.AddSections(end.Origin(),end.fixed->frames,[&](const auto& f){return level+f.elevation;});
            bind(arm,end,level,next++);
        }
    }

    std::vector<PathCurve> paths;
    std::vector<PathRoute> routes;
    std::map<std::size_t,DistrictLink> districts;
    for (auto& [id,parts] : runs) {
        const auto& original=Part(id);
        const auto& contacts=seats[id];
        const auto retain=[&](int a,int b) {
            const auto index=paths.size();
            auto& line=paths.emplace_back(original);
            line.id_=line.source_=index;
            int limits[]={a,b};
            for (int side : {0,1}) {
                const auto it=contacts.find(limits[side]);
                if (it==contacts.end()) continue;
                const auto& seat=it->second[side].value();
                line.ends_[side]=seat.tip;
                line.nodes_[side]=seat.node;
                line.exits_[side]={};
                if (seat.tip.IsStop()) line.reasons_[side]="water-node";
                if (side) line.finishLevel_=seat.level;
                else line.level_=seat.level;
                limits[side]=seat.station;
            }
            if (limits[0]>limits[1]) throw std::runtime_error("reversed link after binding terminal sockets");
            line.KeepGuide(limits[0],limits[1]+1);
            if (auto d=districts_.find(id);d!=districts_.end()) {
                auto& link=districts.emplace(index,d->second).first->second;
                for (int side : {0,1}) if (line.ends_[side].fixed)
                    link.ends[side]=line.ends_[side].Mouth();
            }
            routes.push_back({{index}});
            if (log.is_open()) {
                const auto kind=[](const PathEnd& e) {return !e.fixed ? "edge" : e.IsStop() ? "stop" : "joint";};
                log<<id<<'\t'<<index<<'\t'<<limits[0]<<'\t'<<limits[1]<<'\t'<<line.nodes_[0]<<'\t'<<line.nodes_[1]<<'\t'
                    <<kind(line.ends_[0])<<'\t'<<kind(line.ends_[1])<<'\n';
            }
        };
        for (const auto [a,b] : parts) {
            int from=a;
            for (auto it=contacts.upper_bound(a);it!=contacts.end() && it->first<b;++it) {
                retain(from,it->first);
                from=it->first;
            }
            retain(from,b);
        }
    }
    nextNode_=next;
    routes_=std::move(routes);
    sections_=std::move(paths);
    districts_=std::move(districts);
}

// Resolve the native joint on intact axes. Leave the graph unsplit
// while the deck survey determines which crossings are on two planes.
void PathGraph::PlanJunctionSites(HeightField& domain,std::span<const PathFixture> fixtures,
    const std::filesystem::path& directory)
{
    std::ofstream trace;
    if (!directory.empty()) {
        trace.open(directory/"junction-sites.tsv");
        trace<<"first\tsecond\tx\ty\torigin-x\torigin-y\tcell-x\tcell-y\tpart\n";
    }
    const auto paths=Sections();
    for (std::size_t i=0; i<paths.size(); ++i) for (const auto& other : paths.first(i)) {
        const auto& line=paths[i];
        auto m=ContactOf(line,other,fixtures);
        if (!m || !domain.Contains(m->at)) continue;
        if (trace.is_open()) for (auto p : m->footprint) {
            const auto& body=m->shape->frames;
            const bool frame=std::ranges::find(body,p-m->origin,&CliffFrame::offset)!=body.end();
            trace<<other.source_<<'\t'<<line.source_<<'\t'<<m->at.x<<'\t'<<m->at.y<<'\t'
                <<m->origin.x<<'\t'<<m->origin.y<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<(frame ? "body" : "mouth")<<'\n';
        }
        sites_.emplace(std::minmax(other.source_,line.source_),std::move(*m));
    }
}

FixedSpace PathGraph::ContactSpace::Space() const
{
    return upper ? FixedSpace{} : CrossingSpace(*shape,origin,footprint,level);
}

void PathGraph::DeclareSites(HeightField& domain) const
{
    for (const auto& [pair,site] : sites_) {
        domain.fixtures.Set(CrossingId(pair.first,pair.second),site.Space());
    }
}

BridgeIslands PathGraph::PlanBridgeIslands(TerrainPlan& landscape,const RampPlan& plan,const CliffRules& rules,
    const std::filesystem::path& directory,std::uint32_t seed)
{
    auto& [domain,regions,relief,water,wet,relayBanks,banks]=landscape;
    water.DeclareContacts(domain,rules);
    plan.DeclareRamps(domain);
    const auto paths=Sections();
    BridgeIslands seated;
    const auto surface=[&](Point p) { return ReadBoundaryCell(domain,wet,p); };
    auto references=domain.fixtures.Established();
    std::ofstream log;
    const auto place=[&](const PathCurve& line,const PathCurve& other,const Meeting& m,int owner) {
        std::array axes{JunctionAxis{line,m.arm.first-1,m.arm.last+1},
            JunctionAxis{other,m.crossing.first-1,m.crossing.last+1}};
        SupportSite site;
        site.host=owner;
        BridgeIsland seat{line.Id(),other.Id(),{}};
        FixedSpace heads;
        const std::vector<RimEdge> held(bridgeHeads_.begin(),bridgeHeads_.end());
        const auto count=water.islands.size();
        const auto key=CrossingId(line.source_,other.source_);
        auto placement=domain;
        placement.fixtures.Erase(key);
        const auto added=ProposeJunctionIsland(placement,wet,water,regions,banks,axes,m.at,
                m.footprint,rules,seed,site,heads,held);
        const auto* reason=std::get_if<std::string>(&added);
        const bool attached=!reason && water.islands.size()==count;
        if (!directory.empty()) {
            if (!log.is_open()) {
                log.open(directory/"junction-islands.tsv");
                log<<"section\tother\tx\ty\towner\tresult\tarea\thead-x\thead-y\toutward\n";
            }
            const auto entry=[&]() -> std::ostream& {
                return log<<line.Id()<<'\t'<<other.Id()<<'\t'<<m.at.x<<'\t'<<m.at.y<<'\t'<<site.host<<'\t';
            };
            if (reason) entry()<<*reason<<"\t0\t\t\t\n";
            else if (site.heads.empty()) entry()<<(attached ? "joined\t" : "low island\t")<<std::get<int>(added)<<"\t\t\t\n";
            else for (auto head : site.heads) entry()<<(!owner ? "plateau\t" : attached ? "joined\t" : "island\t")<<std::get<int>(added)<<'\t'
                <<head.high.x<<'\t'<<head.high.y<<'\t'<<head.outward<<'\n';
        }
        if (reason) return;
        // The island was requested for these exact mouths and
        // this joint. Building it does not turn them into an
        // independent ground road beside their own abutments.
        DescribeRegionLevels(regions,domain);
        const int z=domain.Level(m.at);
        auto joint=CrossingSpace(*m.shape,m.origin,m.footprint,z);
        domain.fixtures.Set(key,std::move(joint));
        wet=DescribeWaterOwners(domain,water);
        domain.fixtures.Set(seat.Heads(),std::move(heads));
        seated.emplace(m.at,std::move(seat));
        bridgeHeads_.insert(site.heads.begin(),site.heads.end());
    };
    const auto refresh=[&] {
        const auto raw=DescribeRegionLevels(regions,domain);
        relief=BindRegionGuides(domain,water,raw,banks);
        for (auto& path : sections_) if (districts_.contains(path.Id())) path.ReadTerminalLevels(domain);
    };
    // Terrain can provide the common ground or extend it from a
    // bank. Its updated outline never creates another junction.
    for (std::size_t i=0; i<paths.size(); ++i) {
        const auto& line=paths[i];
        if (!line.AllowsSupport()) continue;
        for (const auto& other : paths.first(i)) {
            const auto* site=Site(line.source_,other.source_);
            if (!site || site->upper || !other.AllowsSupport()) continue;
            for (auto p : site->footprint) references.Occupy(p);
            const auto at=surface(site->at);
            if (!at.waterOwner && at.level>=site->level) continue;
            const auto m=CrossingFootprint(line,other,std::span(site->shape,1));
            if (!m || m->at!=site->at || m->origin!=site->origin)
                throw std::logic_error("junction no longer on its road");
            place(line,other,*m,at.waterOwner);
        }
    }
    if (!seated.empty()) refresh();
    ClearBankApproaches(domain,wet,regions,relief,water,references,directory);
    if (!seated.empty() && !directory.empty()) {
        auto view=domain;
        const auto raw=DescribeRegionLevels(regions,view);
        SaveLevelView(directory/"junction-islands.state",domain);
        SaveWaterSurface(directory/"junction-islands-water.tsv",domain,wet);
        SaveContours(directory/"junction-islands.txt",raw);
    }
    return seated;
}

// A transverse translation can affect more than one crossing on the
// same straight reach. Project them together, retaining their order.
// The editable limits are the two existing turns or terminal rays.
void PathGraph::ProjectJunctions(const TerrainPlan& landscape,const BridgeIslands& seated,const PathBridges& elevated,
    const CliffRules& rules,const std::filesystem::path& directory)
{
    const auto& [domain,regions,relief,waterPlan,wet,relayBanks,banks]=landscape;
    if (sections_.size()<2 && proposals_.empty()) return;
    auto rims=landscape.Boundaries();
    // Only the owner must retain the entire bridge axis. A transverse
    // line at the same XY is precisely the one that needs to move.
    std::map<std::size_t,std::set<Point>> fixedAxes;
    for (const auto& bridge : elevated.spans) {
        auto& axis=fixedAxes[bridge.banks.front().section];
        for (int i=0; i<=bridge.span.Length(); ++i) axis.insert(bridge.span.At(i));
    }
    const auto readPlanes=[&](const PathCurve& line) { ReadPlanes(line,domain,wet,rims,fixedAxes[line.Id()]); };
    for (const auto& line : sections_) readPlanes(line);
    std::ofstream log,targets,exits,merges;
    const auto water=[&](Point p) { return !wet.empty() && domain.Contains(p) && wet[domain.Index(p)]; };
    const auto blocked=[](const FixedSpace& space,const Meeting& m,Point shift,int level) -> SpaceConflict {
        for (auto p : m.body) if (space.landings.contains(p+shift)) return {p+shift,"fixed landing"};
        for (auto p : m.footprint) if (auto why=space.Conflict(p+shift,level)) return why;
        return {};
    };
    const auto plane=[&](const PathCurve& line,Point p) {
        const auto guide=line.Guide();
        return StationLevel(line,std::ranges::find(guide,p)-guide.begin());
    };
    // A contact moves along the other curve. Keep its incident reach
    // and every other affected socket together until the order is known.
    struct Reach {
        PathCurve* line;
        std::vector<Meeting> group;
        CurveCut movable;
        Point step;
        bool move=false;
        int run=0;
        std::vector<Meeting> adjacent;
        std::map<Point,std::array<CurveCut,2>> bends;
        std::set<Point> rejected;
        const Meeting& Seat() const { return group.front(); }
    };
    const auto project=[](std::span<CurveCut> intervals,int size,const auto& available,
        const Reach& reach,const char* part) {
        try { SeparateCurveIntervals(intervals,size,available); }
        catch (const std::runtime_error& error) {
            const auto& pivot=reach.Seat();
            throw std::runtime_error("junction "+std::string(part)+" at ("+std::to_string(pivot.at.x)+","
                +std::to_string(pivot.at.y)+") carrier "+std::to_string(pivot.carrier.Id())+" arm "
                +std::to_string(reach.line->Id())+" "+error.what());
        }
    };
    const auto straight=[&](const PathCurve& path) {
        const auto it=districts_.find(path.Id());
        return it!=districts_.end() && it->second.straight;
    };
    const auto obstructed=[&](const Meeting& m) -> SpaceConflict {
        if (auto why=blocked(domain.fixtures.Established(),m,{},plane(m.carrier,m.at))) return why;
        for (auto p : m.footprint) if (water(p)) return {p,"water in junction footprint"};
        return {};
    };
    BendSpace space(domain,wet,rules,Sections());
    const auto connect=[&](const Reach& reach,Point shift,SharedReach* host,std::array<CurveCut,2>& bends,
        std::optional<CurveCut> range={}) {
        const auto& line=*reach.line;
        const auto& group=reach.group;
        const auto movable=reach.movable;
        const auto v=reach.step;
        const auto family=line.Profile().family;
        const auto b=line.Guide();
        const int l=range ? range->first : std::ranges::min_element(group,{},[](const Meeting& m){return m.arm.first;})->arm.first-1;
        const int r=range ? range->last : std::ranges::max_element(group,{},[](const Meeting& m){return m.arm.last;})->arm.last+1;
        bends={CurveCut{l,l},CurveCut{r,r}};
        if (host) for (int k : {0,1}) if (host->approach[k]) {
            const int target=k ? std::max(r,*host->approach[k]) : std::min(l,*host->approach[k]);
            bends[k]={target,target};
        }
        if (districts_.contains(line.Id())) space.Aim(line,shift,movable,bends,host!=nullptr);
        if (!TrySeparateCurveIntervals(bends,int(b.size()),[&](std::size_t k,CurveCut cut) {
            const int n=cut.first;
            // A free district exit over open water can continue straight
            // on the translated axis. The end of the domain is farther
            // than every local bend, so an available return always wins.
            if (k ? n==movable.last && n+1==int(b.size()) : !n && !movable.first) {
                if (host || range || !districts_.contains(line.Id()) || !line.PrefersHighExit(int(k)) || line.Ends()[k].fixed)
                    return false;
                const auto start=b[k ? r : l]+shift;
                if (!domain.Contains(start)) return false;
                const auto end=PathEnd::ToBoundary(domain,start,line.Ends()[k].socket.facing,line.Profile().lanes);
                return water(end.terminal) && end.terminal!=start;
            }
            if (n<=movable.first || n>=movable.last || (k ? n<r : n>l)) return false;
            const auto step=k ? v : Point{}-v;
            // A bridge cannot turn at either cut. Only inspect the two
            // corners and their incident cross sections. The connecting
            // leg can cross other shores and levels like any other guide.
            const Point across{(shift.x>0)-(shift.x<0),(shift.y>0)-(shift.y<0)};
            const int outer=rules.TurnReach(family,step,across);
            const int inner=host ? 0 : rules.TurnReach(family,Point{}-step,Point{}-across);
            if (k ? n+outer>movable.last || n-inner<r : n-outer<movable.first || n+inner>l) return false;
            // A long approach can sweep across an originally dry
            // crossing beyond the requested group. Preserve its sockets.
            for (const auto& m : reach.adjacent) {
                if (k ? m.arm.first<=r : m.arm.last>=l) continue;
                if (k ? n+outer<m.arm.first : n-outer>m.arm.last) continue;
                if (range || (k ? n-inner<=m.arm.last : n+inner>=m.arm.first)) return false;
                const auto g=m.carrier.Guide();
                if (std::ranges::find(g,m.at+shift)==g.end()) return false;
                for (const auto p : m.footprint)
                    if (!domain.Contains(p+shift) || water(p+shift)) return false;
                if (blocked(domain.fixtures.Established(),m,shift,plane(m.carrier,m.at+shift))) return false;
            }
            const auto from=b[n],to=from+shift;
            bool clear=true;
            const auto contact=[&](Point p) {
                if (!domain.Contains(p) || water(p) || !domain.fixtures.Established().Free(p,StationLevel(line,n))) clear=false;
                for (const auto& m : group) if (m.body.contains(p-shift)) clear=false;
            };
            line.VisitFootprint(rules,contact,std::array{from+step,from,from+across});
            if (host) {
                if (!clear) return false;
                const auto join=JoinCut(domain,wet,rules,*host,line,to,from,true);
                if (!join) return false;
                host->mouths.emplace(to,*join);
                return true;
            }
            line.VisitFootprint(rules,contact,std::array{to-across,to,to-step});
            return clear;
        })) return false;
        return true;
    };
    // PlanLinks / ShareSection own both forks and all internal cuts.
    // Projection edits only the incoming guide and records the overlap.
    std::map<std::size_t,std::set<Point>> borrowed;
    std::map<std::size_t,std::vector<SharedReach::Contact>> forks;
    const auto recordShare=[&](const PathCurve& line,const PathCurve& host,Point at,Point a,Point b) {
        if (!directory.empty()) {
            if (!merges.is_open()) {
                merges.open(directory/"junction-shares.tsv");
                merges<<"route\thost\tx\ty\tfirst-x\tfirst-y\tlast-x\tlast-y\n";
            }
            merges<<line.Id()<<'\t'<<host.Id()<<'\t'<<at.x<<'\t'<<at.y<<'\t'
                <<a.x<<'\t'<<a.y<<'\t'<<b.x<<'\t'<<b.y<<'\n';
        }
    };
    const auto share=[&](Reach& reach,const Meeting& m,const PathCurve& host,Point at,Point& shift) {
        auto& line=*reach.line;
        if (&host==&line || line.Profile().lanes>host.Profile().lanes || std::ranges::find(host.Guide(),at)==host.Guide().end()) return false;
        const auto delta=at-m.at;
        if (delta.x*reach.step.x+delta.y*reach.step.y || delta==Point{}) return false;
        const auto surface=[&](Point p){ return ReadBoundaryCell(domain,wet,p); };
        const auto hits=Intersections({&host,1},domain,surface,rims);
        SharedReach sharing{host,domain.fixtures.Established()};
        sharing.contacts=forks[host.Id()];
        sharing.ReserveContacts(plane,Sections(),line,rules);
        const int pivot=int(std::ranges::find(line.Guide(),m.at)-line.Guide().begin());
        sharing.AimAtBanks(domain,rules,hits,at,reach.step,pivot);
        std::array<CurveCut,2> cuts;
        if (!connect(reach,delta,&sharing,cuts)) return false;
        const auto guide=host.Guide();
        const auto a=line.Guide()[cuts[0].first]+delta,b=line.Guide()[cuts[1].first]+delta;
        const auto start=std::ranges::find(guide,a),end=std::ranges::find(guide,b);
        if (std::abs(end-start)!=cuts[1].first-cuts[0].first) return false;
        // Only the chosen mouths occupy space. Later branches use
        // the same native cuts as ordinary contacts on this trunk.
        for (auto p : {a,b}) forks[host.Id()].push_back({sharing.mouths.at(p),p});
        reach.bends.insert_or_assign(delta,cuts);
        borrowed[line.Id()].insert(std::min(start,end),std::max(start,end)+1);
        recordShare(line,host,at,a,b);
        shift=delta;
        return true;
    };
    const auto borrow=[&](Reach& reach,Point& shift,const Reach* neighbor) {
        auto& line=*reach.line;
        if (straight(line) || !districts_.contains(line.Id())) return false;
        for (const auto& m : reach.group) for (const auto& [at,site] : seated) {
            if (m.carrier.Id()!=site.a && m.carrier.Id()!=site.b) continue;
            if (std::ranges::none_of(site.spans,[&](FixtureId id) {
                const auto& span=domain.fixtures.Items().at(id);
                return span.overhead.Meets(m.at,plane(m.carrier,m.at)) ||
                    blocked(span,m,shift,plane(m.carrier,m.at+shift));
            })) continue;
            return share(reach,m,Part(m.carrier.Id()==site.a ? site.b : site.a),at,shift);
        }
        return neighbor && districts_.contains(neighbor->line->Id())
            && share(reach,reach.Seat(),*neighbor->line,neighbor->Seat().at,shift);
    };
    const auto translate=[&](Reach& reach,Point shift,const Reach* neighbor) {
        const bool shared=borrow(reach,shift,neighbor);
        if (!shared && shift==Point{}) return;
        auto& line=*reach.line;
        const auto& group=reach.group;
        const auto b=line.Guide();
        const auto& bends=reach.bends.at(shift);
        if (!directory.empty()) {
            if (!targets.is_open()) {
                targets.open(directory/"junction-targets.tsv");
                targets<<"carrier\tarm\tfrom-x\tfrom-y\tto-x\tto-y\trole\tx\ty\n";
            }
            if (!shared) for (const auto& m : group) for (auto p : m.footprint) {
                const auto target=m.at+shift;
                targets<<m.carrier.Id()<<'\t'<<line.Id()<<'\t'<<m.at.x<<'\t'<<m.at.y<<'\t'<<target.x<<'\t'<<target.y
                    <<'\t'<<(m.body.contains(p) ? "body" : "landing")<<'\t'<<p.x+shift.x<<'\t'<<p.y+shift.y<<'\n';
            }
        }
        const auto start=bends.front().first,finish=bends.back().first;
        const auto moveExit=[&](int side) {
            auto& end=line.ends_[side];
            const auto old=end.terminal;
            end=PathEnd::ToBoundary(domain,group.front().at+shift,end.socket.facing,line.Profile().lanes);
            const auto z=domain.Level(end.terminal);
            if (side) line.finishLevel_=z;
            else line.level_=z;
            if (!directory.empty()) {
                if (!exits.is_open()) {
                    exits.open(directory/"junction-exits.tsv");
                    exits<<"section\tend\tfrom-x\tfrom-y\tto-x\tto-y\n";
                }
                exits<<line.Id()<<'\t'<<side<<'\t'<<old.x<<'\t'<<old.y<<'\t'
                    <<end.terminal.x<<'\t'<<end.terminal.y<<'\n';
            }
            return end.socket.cell;
        };
        const auto from=start ? b[start]+shift : moveExit(0);
        const bool returns=finish+1<int(b.size());
        const auto to=returns ? b[finish]+shift : moveExit(1);
        line.guide_=ShiftLeg(b,start,finish,from,to);
        space.Refresh(Sections());
        readPlanes(line);
        if (!directory.empty()) {
            if (!log.is_open()) {
                log.open(directory/"junction-projections.tsv");
                log<<"carrier\tarm\tfrom-x\tfrom-y\tto-x\tto-y\tfirst\tlast\n";
            }
            for (const auto& m : group) {
                const auto target=m.at+shift;
                log<<m.carrier.Id()<<'\t'<<line.Id()<<'\t'<<m.at.x<<'\t'<<m.at.y<<'\t'<<target.x<<'\t'<<target.y
                    <<'\t'<<start<<'\t'<<finish<<'\n';
            }
        }
    };
    // A fixed abutment ends an editable reach just as an existing
    // corner does. A translation cannot silently carry its island along.
    // Each continuous wet interval has at most one break. Until the
    // final cut, other contacts within it no longer need a junction.
    std::map<std::size_t,std::set<Point>> interrupted;
    std::map<std::size_t,std::vector<Point>> gaps;
    const auto interrupt=[&](const PathCurve& path,Point p) {
        auto& omitted=interrupted[path.Id()];
        if (omitted.contains(p)) return;
        gaps[path.Id()].push_back(p);
        const auto g=path.Guide();
        const auto n=int(std::ranges::find(g,p)-g.begin());
        for (int step : {-1,1})
            for (int i=n; i>=0 && i<int(g.size()) && water(g[i]); i+=step) omitted.insert(g[i]);
    };
    for (const auto& carrier : sections_) {
        const auto guide=carrier.Guide();
        std::vector<Reach> reaches;
        for (auto& line : sections_) {
            if (&line==&carrier) continue;
            auto m=CrossingFootprint(line,carrier,rules.PathFixtures());
            if (!m || !domain.Contains(m->at)) continue;
            if (plane(carrier,m->at)!=plane(line,m->at) && !water(m->at)) continue;
            // Only the other axis can bend away from a fixed deck.
            const auto& fixed=fixedAxes[line.Id()];
            if (fixed.contains(m->at)) continue;
            // Two fixed axes still need the same dry, unobstructed plane.
            // They have no translation, turn, merge or interruption to project.
            if (straight(line) && straight(carrier)) {
                if (auto why=obstructed(*m))
                    throw std::runtime_error("junction contact at ("+std::to_string(m->at.x)+","
                        +std::to_string(m->at.y)+") carrier "+std::to_string(carrier.Id())+" arm "
                        +std::to_string(line.Id())+" "+why.Describe());
                continue;
            }
            if (borrowed[line.Id()].contains(m->at) || borrowed[carrier.Id()].contains(m->at)) continue;
            if (interrupted[line.Id()].contains(m->at) || interrupted[carrier.Id()].contains(m->at)) continue;
            const auto b=line.Guide();
            const auto v=b[m->arm.first]-b[m->arm.first-1];
            const auto movable=StraightReach(b,m->arm,v,fixed);
            reaches.push_back({&line,{*m},movable,v,bool(obstructed(*m))});
        }
        std::ranges::sort(reaches,{},[](const Reach& r){ return r.Seat().crossing.first; });
        // A change of elevation must fit between the actual mouths.
        // If it does not, free the side nearest the change of plane.
        bool crowded=false,nearby=false;
        const auto close=[&](const Reach& a,const Reach& b,Point gap) {
            return districts_.contains(a.line->Id()) && districts_.contains(b.line->Id())
                && a.line->Profile().lanes<=b.line->Profile().lanes
                && std::abs(gap.x)+std::abs(gap.y)<=MergeDistance && gap.x*a.step.x+gap.y*a.step.y==0;
        };
        for (std::size_t i=1; i<reaches.size(); ++i) {
            const auto& a=reaches[i-1].Seat();
            const auto& b=reaches[i].Seat();
            const int available=b.crossing.first-a.crossing.last-2;
            if (available<0) crowded=true;
            nearby=nearby || close(reaches[i],reaches[i-1],a.at-b.at) || close(reaches[i-1],reaches[i],b.at-a.at);
            // An automatic contact has no specified elevation. Let
            // the common footprint editor choose its supporting side.
            if (districts_.contains(carrier.Id()) && districts_.contains(reaches[i-1].line->Id())
                && districts_.contains(reaches[i].line->Id())) continue;
            const int run=LandingRun(rules,carrier,guide[a.crossing.first]-guide[a.crossing.first-1],
                plane(carrier,b.at)-plane(carrier,a.at));
            if (!run || available>=run) continue;
            reaches[i-1].run=run;
            int l=a.crossing.last,r=b.crossing.first;
            while (l<b.crossing.first && StationLevel(carrier,l)==plane(carrier,a.at)) ++l;
            while (r>a.crossing.last && StationLevel(carrier,r)==plane(carrier,b.at)) --r;
            reaches[l-a.crossing.last<=b.crossing.first-r ? i-1 : i].move=true;
        }
        const auto moving=std::ranges::find(reaches,true,&Reach::move);
        if (moving==reaches.end() && !crowded && !nearby) continue;
        std::vector<CurveCut> intervals;
        for (auto& reach : reaches) {
            const auto cut=reach.Seat().crossing;
            intervals.push_back({cut.first-1,cut.last+1+reach.run});
            std::vector<Meeting> along;
            auto extent=reach.Seat().arm;
            for (const auto& other : sections_) {
                if (&other==&carrier || &other==reach.line) continue;
                auto m=CrossingFootprint(*reach.line,other,rules.PathFixtures());
                if (!m || m->arm.first<=reach.movable.first || m->arm.last>=reach.movable.last
                    || plane(other,m->at)!=plane(*reach.line,m->at)) continue;
                if (borrowed[other.Id()].contains(m->at) || borrowed[reach.line->Id()].contains(m->at)) continue;
                if (interrupted[other.Id()].contains(m->at) || interrupted[reach.line->Id()].contains(m->at)) continue;
                if (obstructed(*m)) {
                    extent.first=std::min(extent.first,m->arm.first);
                    extent.last=std::max(extent.last,m->arm.last);
                }
                along.push_back(std::move(*m));
            }
            // The whole translated leg moves, including any initially
            // unobstructed contacts between the two outermost cuts.
            for (auto& m : along) {
                if (m.arm.last>=extent.first && m.arm.first<=extent.last) reach.group.push_back(std::move(m));
                else reach.adjacent.push_back(std::move(m));
            }
        }
        // The interval includes the two ordinary sockets. Adjacent
        // intervals can share one socket, never a fixed body.
        const auto available=[&](std::size_t index,CurveCut cut) {
            auto& reach=reaches[index];
            const auto& pivot=reach.Seat();
            const auto& line=*reach.line;
            const auto family=line.Profile().family;
            const auto v=reach.step;
            const auto shift=guide[cut.first]-guide[pivot.crossing.first-1];
            if (shift==Point{}) return !reach.move;
            if (straight(line)) return false;
            for (const auto& m : reach.group) if (seated.contains(m.at)) return false;
            if (shift.x*v.x+shift.y*v.y || guide[cut.last-reach.run]!=guide[pivot.crossing.last+1]+shift) return false;
            const auto width=rules.CrossSection(family,v);
            for (auto p : width) if (std::ranges::find(width,p+shift)!=width.end()) return false;
            const Point across{(shift.x>0)-(shift.x<0),(shift.y>0)-(shift.y<0)};
            for (auto step : {v,Point{}-v}) {
                const int run=rules.TurnReach(family,across,step)+rules.TurnReach(family,Point{}-across,Point{}-step);
                if (std::abs(shift.x)+std::abs(shift.y)<=run) return false;
            }
            for (const auto& m : reach.group) {
                const auto center=m.at+shift;
                const auto g=m.carrier.Guide();
                const auto target=std::ranges::find(g,center);
                const auto delta=target-std::ranges::find(g,m.at);
                if (!domain.Contains(center) || target==g.end()
                    || m.crossing.first+delta<=0 || m.crossing.last+delta+1>=int(g.size())) return false;
                const int level=StationLevel(m.carrier,target-g.begin());
                if ((line.LevelOnly() && line.Level()!=level) || blocked(domain.fixtures.Established(),m,shift,level)) return false;
                for (auto p : m.footprint) {
                    p=p+shift;
                    if (!domain.Contains(p) || water(p)
                        || ExcludedBy(m.carrier,p) || ExcludedBy(line,p)) return false;
                }
            }
            if (reach.bends.contains(shift)) return true;
            if (reach.rejected.contains(shift)) return false;
            std::array<CurveCut,2> bends;
            if (connect(reach,shift,nullptr,bends)) {
                reach.bends.emplace(shift,bends);
                return true;
            }
            reach.rejected.insert(shift);
            return false;
        };
        const auto inOrder=[&](std::size_t i,CurveCut c) {
            return (!i || reaches[i-1].move || c.first>=intervals[i-1].last)
                && (i+1==intervals.size() || reaches[i+1].move || c.last<=intervals[i+1].first);
        };
        // A translation without both pairs of corners is not a legal
        // position. If the other guide is still editable, leave this
        // crossing to its transverse projection before any guide is cut.
        for (std::size_t i=0; i<reaches.size(); ++i) {
            auto& reach=reaches[i];
            if (!reach.move || reach.run) continue;
            std::array single{intervals[i]};
            if (TrySeparateCurveIntervals(single,int(guide.size()),[&](std::size_t,CurveCut c) {
                return inOrder(i,c) && available(i,c);
            })) continue;
            if (reach.line->Id()>carrier.Id()) {
                reach.move=false;
                continue;
            }
            // Both axes were considered. Authorize a break only for
            // an automatic route at an actual water crossing. Never
            // discard an explicit end or substitute a break for a cut.
            const auto& other=*reach.line;
            const auto& lower=carrier.Profile().family==BoundaryFamily::Trail ? carrier : other;
            if (!straight(lower) && water(reach.Seat().at) && districts_.contains(lower.Id()) && reach.bends.empty()) {
                interrupt(lower,reach.Seat().at);
                reach.move=false;
            }
        }
        for (auto& reach : reaches)
            if (interrupted[carrier.Id()].contains(reach.Seat().at)) reach.move=false;
        // Retain a valid neighbouring contact whenever the displaced
        // reach fits beside it. Otherwise the nearest choice can sweep
        // a second dry junction across a bend it never needed to move.
        project(intervals,int(guide.size()),[&](std::size_t i,CurveCut cut) {
            return (crowded || !reaches[i].move || inOrder(i,cut)) && available(i,cut);
        },moving==reaches.end() ? reaches.front() : *moving,"contact");
        struct Connection { Reach* arm; Point shift; const Reach* trunk; int distance; };
        std::vector<Connection> joins;
        for (std::size_t i=0; i<reaches.size(); ++i) {
            auto& reach=reaches[i];
            const auto shift=guide[intervals[i].first]-guide[reach.Seat().crossing.first-1];
            if (borrowed[reach.line->Id()].contains(reach.Seat().at)) continue;
            // Select a through route across the whole local group.
            // A trail can join a highway, never the reverse. Among
            // peers retain the longest unbroken straight reach.
            const auto priority=[](const Reach& r) {
                return std::tuple{r.line->Profile().lanes,r.movable.last-r.movable.first,
                    -static_cast<int>(r.line->Id())};
            };
            const Reach* neighbor=nullptr;
            for (std::size_t j=0; j<reaches.size(); ++j) {
                const auto& other=reaches[j];
                if (j==i || other.move || intervals[j].first!=other.Seat().crossing.first-1
                    || borrowed[other.line->Id()].contains(other.Seat().at)) continue;
                if (!neighbor && shift==Point{} && priority(other)<=priority(reach)) continue;
                if (neighbor && priority(other)<=priority(*neighbor)) continue;
                const auto gap=other.Seat().at-reach.Seat().at;
                if (close(reach,other,gap-shift) || close(reach,other,gap)) neighbor=&other;
            }
            if (shift!=Point{} || neighbor) {
                const auto d=neighbor ? neighbor->Seat().at-reach.Seat().at : Point{};
                joins.push_back({&reach,shift,neighbor,std::abs(d.x)+std::abs(d.y)});
            }
        }
        // Give the most distant feeder the inside forks. Nearer lines
        // leave earlier, so their unshared arms cannot cross that feeder.
        std::ranges::stable_sort(joins,std::greater{},&Connection::distance);
        for (const auto& join : joins) translate(*join.arm,join.shift,join.trunk);
    }
    std::set<Point> anchors;
    for (const auto& [route,axis] : fixedAxes) anchors.insert(axis.begin(),axis.end());
    for (const auto& [route,overlap] : borrowed) anchors.insert(overlap.begin(),overlap.end());
    // A detour can run alongside the road it crosses. Let the through
    // road use the dry bends as its two native branch mouths and retain
    // every crossing between them on the single common stretch.
    const auto align=[&](PathCurve& host,const PathCurve& guest,const Meeting& crossing) {
        const auto g=guest.Guide(),h=host.Guide();
        const auto pivot=int(std::ranges::find(g,crossing.at)-g.begin());
        const auto v=g[pivot+1]-g[pivot];
        const auto side=StraightReach(g,{pivot,pivot},v,anchors);
        const int edge=pivot-side.first<side.last-pivot ? side.first : side.last;
        const int sign=edge<pivot ? -1 : 1;
        if (std::abs(edge-pivot)>MergeDistance || !edge || edge+1>=int(g.size())) return;
        const auto shift=g[edge]-crossing.at;
        const auto step=h[crossing.crossing.first]-h[crossing.crossing.first-1];
        const auto along=g[edge+sign]-g[edge];
        if (along!=step && along!=Point{}-step) return;
        const auto common=StraightReach(g,{edge,edge},sign<0 ? Point{}-along : along,anchors);
        if (!common.first || common.last+1>=int(g.size())) return;
        for (int j=common.first; j<=common.last; ++j)
            if (anchors.contains(g[j])) return;
        const auto a=g[common.first],b=g[common.last];
        const auto limits=StraightReach(h,crossing.crossing,step,anchors);
        int l=int(std::ranges::find(h,a-shift)-h.begin()),r=int(std::ranges::find(h,b-shift)-h.begin());
        if (l>r) std::swap(l,r);
        if (l<=limits.first || r>=limits.last || r-l!=common.last-common.first) return;
        Reach reach{&host,{},limits,step};
        for (const auto& other : sections_) {
            if (&other==&host || &other==&guest) continue;
            auto m=CrossingFootprint(host,other,rules.PathFixtures());
            if (!m || m->arm.last<limits.first || m->arm.first>limits.last) continue;
            if (m->arm.last<l || m->arm.first>r) {
                reach.adjacent.push_back(std::move(*m));
                continue;
            }
            const auto on=other.Guide();
            if (std::ranges::find(on,m->at+shift)==on.end() || blocked(domain.fixtures.Established(),*m,shift,domain.Level(m->at+shift))) return;
            for (auto p : m->footprint) if (water(p+shift)) return;
            reach.group.push_back(std::move(*m));
        }
        std::array<CurveCut,2> cuts;
        if (!connect(reach,shift,nullptr,cuts,CurveCut{l,r})) return;
        const int first=cuts[0].first,last=cuts[1].first;
        for (int j=first; j<=last; ++j)
            if (anchors.contains(h[j])) return;
        auto moved=host;
        moved.guide_=ShiftLeg(h,first,last,h[first]+shift,h[last]+shift);
        // A translated interior contact may now lie on a bend in the
        // crossing road. Its four actual mouths still have to bind.
        for (const auto& m : reach.group) {
            const auto hit=CrossingFootprint(moved,m.carrier,rules.PathFixtures());
            if (!hit || hit->at!=m.at+shift) return;
        }
        SharedReach sharing{moved,domain.fixtures.Established()};
        sharing.ReserveContacts(plane,Sections(),guest,rules);
        const auto left=StraightReach(g,{common.first,common.first},a-g[common.first-1],anchors);
        const auto right=StraightReach(g,{common.last,common.last},g[common.last+1]-b,anchors);
        const auto entry=JoinCut(domain,wet,rules,sharing,guest,a,g[left.first],false);
        const auto exit=JoinCut(domain,wet,rules,sharing,guest,b,g[right.last],false);
        if (!entry || !exit || std::max(entry->first,exit->first)<std::min(entry->last,exit->last)+2) return;
        const auto ordered=host.Id()<guest.Id() ? g : moved.Guide();
        const auto opposite=host.Id()<guest.Id() ? moved.Guide() : g;
        const auto hit=std::ranges::find_if(ordered,[&](Point p){ return std::ranges::find(opposite,p)!=opposite.end(); });
        if (hit==ordered.end() || (*hit!=a && *hit!=b) || CommonEnd(opposite,ordered,*hit)!=(*hit==a ? b : a)) return;
        host.guide_=std::move(moved.guide_);
        space.Refresh(Sections());
        readPlanes(host);
        recordShare(guest,host,crossing.at,a,b);
        anchors.insert(g.begin()+common.first,g.begin()+common.last+1);
    };
    for (auto& host : sections_) for (const auto& guest : sections_) {
        if (&guest==&host || straight(host) || !districts_.contains(host.Id()) || !districts_.contains(guest.Id())
            || gaps.contains(host.Id()) || gaps.contains(guest.Id()) || guest.Profile().lanes>host.Profile().lanes) continue;
        auto crossing=CrossingFootprint(guest,host,rules.PathFixtures());
        if (!crossing || anchors.contains(crossing->at)) continue;
        align(host,guest,*crossing);
    }
    std::ofstream stops;
    if (!directory.empty() && !gaps.empty()) {
        stops.open(directory/"junction-stops.tsv");
        stops<<"route\tcontinuation\tx\ty\tend-x\tend-y\tstart-x\tstart-y\n";
    }
    for (auto& [id,points] : gaps) {
        const auto guide=Part(id).Guide();
        std::ranges::sort(points,std::greater{},[&](Point p){ return std::ranges::find(guide,p)-guide.begin(); });
        for (auto p : points) {
            const auto previous=sections_.size();
            SeparateAtWater(id,p,domain,wet,rules,stops);
            if (sections_.size()!=previous) readPlanes(sections_.back());
        }
        readPlanes(Part(id));
    }
}

// A water interruption creates two real, independently traceable
// routes. Retain both outer endpoints and bind two native stop pieces
// on dry banks. The two new nodes are deliberately not connected.
void PathGraph::SeparateAtWater(std::size_t route,Point at,const HeightField& domain,
    const CurveRegionValues& wet,const CliffRules& rules,std::ofstream& log)
{
    auto& path=Part(route);
    auto guide=path.Guide();
    const int index=int(std::ranges::find(guide,at)-guide.begin());
    if (index==int(guide.size())) return;
    if (!index || index+1>=int(guide.size())) throw std::logic_error("terminal cannot be a crossing");
    const auto step=guide[index+1]-at;
    const auto land=[&](Point p) { return domain.Contains(p) && !wet[domain.Index(p)]; };
    const auto stop=[&](std::size_t side,int n) -> std::optional<PathEnd> {
        const int sign=side ? 1 : -1;
        if ((n-index)*sign<=0 || n+sign<=0 || n+sign+1>=int(guide.size())) return {};
        const Point inward=side ? step : Point{}-step;
        if (guide[n]!=at+Point{step.x*(n-index),step.y*(n-index)} || guide[n+sign]!=guide[n]+inward
            || !land(guide[n])) return {};
        const int facing=int(std::ranges::find(Direction,inward)-Direction.begin());
        const int level=domain.Level(guide[n]);
        const auto free=[&](Point p) {
            return land(p) && domain.Level(p)==level && domain.fixtures.Established().Free(p,level) && !ExcludedBy(path,p);
        };
        auto end=PathEnd::Stop(domain,rules.PathFixtures(),path.Profile().family,
            {guide[n],facing,CliffPort::Center},free);
        if (!end || end->socket.cell!=guide[n+sign] || !CheckMouth(domain,end->socket,path.Profile().lanes,free)) return {};
        return end;
    };
    std::array cuts{CurveCut{index,index},CurveCut{index,index}};
    if (!TrySeparateCurveIntervals(cuts,int(guide.size()),[&](std::size_t k,CurveCut c) {
        return stop(k,c.first).has_value();
    })) throw std::runtime_error("no bank for a junction stop at ("+std::to_string(at.x)+","+std::to_string(at.y)+")");
    const auto a=cuts[0].first,b=cuts[1].first;
    const auto removed=guide.subspan(a,b-a+1);
    for (const auto head : bridgeHeads_)
        if (std::ranges::find(removed,head.high)!=removed.end())
            throw std::runtime_error("junction break would remove an abutment at ("+std::to_string(at.x)+","+std::to_string(at.y)+")");
    auto tail=path;
    tail.source_=tail.id_=sections_.size();
    for (int i : {0,1}) {
        auto& part=i ? tail : path;
        part.ends_[1-i]=*stop(i,cuts[i].first);
        part.nodes_[1-i]=nextNode_++;
        part.reasons_[1-i]="water-crossing";
        part.exits_[1-i]={};
    }
    path.finishLevel_=domain.Level(guide[a]);
    tail.level_=domain.Level(guide[b]);
    if (log.is_open()) log<<route<<'\t'<<tail.Id()<<'\t'<<at.x<<'\t'<<at.y<<'\t'<<guide[a].x<<'\t'
        <<guide[a].y<<'\t'<<guide[b].x<<'\t'<<guide[b].y<<'\n';
    path.KeepGuide(0,a);
    tail.KeepGuide(b+1,tail.Guide().size());
    routes_.push_back({{tail.Id()}});
    sections_.push_back(std::move(tail));
}

void PathGraph::AttachBranches(const MapDomain& domain,std::span<const PathFixture> fixtures)
{
    // Route pairs can refer to the same two physical segments. Collect
    // all the users at this contact before the cut consumes the station.
    std::set<std::tuple<Point,std::size_t,std::size_t>> handled;
    std::set<std::size_t> unavailable;
    for (auto& proposal : proposals_) {
        if (const auto* other=std::get_if<std::size_t>(&proposal.incoming)) {
            const auto at=proposal.contact.value();
            if (handled.contains({at,proposal.target,*other})) continue;
            const auto* trunk=Locate(proposal.target,at);
            const auto* branch=Locate(*other,at);
            // Earlier forks can transfer a route onto a deck. Resolve
            // the physical plane again before cutting a point crossing.
            const auto plane=[&](const PathCurve& part) {
                const auto g=part.Guide();
                return StationLevel(part,std::ranges::find(g,at)-g.begin());
            };
            if (trunk && branch && (trunk==branch || plane(*trunk)!=plane(*branch))) continue;
            const auto users=[&](const PathCurve* path) {
                std::vector<std::size_t> result;
                if (path) for (std::size_t i=0; i<routes_.size(); ++i)
                    if (std::ranges::find(routes_[i],path->Id(),&PathUse::section)!=routes_[i].end())
                        result.push_back(i);
                return result;
            };
            const auto a=users(trunk),b=users(branch);
            for (auto i : a) for (auto j : b)
                handled.emplace(at,std::min(i,j),std::max(i,j));
        }
        changes_.push_back(InsertJunction(domain,proposal,fixtures));
        const auto* other=std::get_if<std::size_t>(&proposal.incoming);
        if (other && !changes_.back().applied && services_.contains(*other))
            unavailable.insert(*other);
    }
    proposals_.clear();
    for (auto route : unavailable) if (!Withdraw(route))
        throw std::runtime_error("cannot detach conflicting optional service "+std::to_string(route));
}

// Road stations are local to the current section. A cut retains its
// interval attributes, including both channel contacts and fixed seats.
void PathCurve::KeepGuide(std::size_t first,std::size_t past)
{
    if (past<first || past>guide_.size()) throw std::out_of_range("invalid path cut");
    if (intervals_.Size()) {
        if (intervals_.Size()!=int(guide_.size())) throw std::logic_error("path profile no longer follows its guide");
        intervals_=past==first ? PathIntervals{} : intervals_.Slice({int(first),int(past)-1});
    }
    guide_.resize(past);
    guide_.erase(guide_.begin(),guide_.begin()+first);
}

std::size_t PathGraph::Split(std::size_t target,std::size_t id,CurveCut cut,std::size_t node,
    std::span<const PathEnd> joins,std::optional<PathUse> shared)
{
    if (std::ranges::find(routes_.at(target),id,&PathUse::section)==routes_[target].end())
        throw std::logic_error("cut outside the requested route");
    auto& before=Part(id);
    auto after=before;
    before.ends_[1]=joins[0];
    after.finishLevel_=after.EndLevel(1);
    if (joins[0].fixed->IsGrade() || joins[0].fixed->IsSpan()) {
        before.finishLevel_=before.Level();
        after.level_=joins[0].Datum(before.Level())+joins[1].fixed->ports[joins[1].port].elevation;
        before.inset_[1]=after.inset_[0]=0;
    } else {
        const auto removed=before.Guide().subspan(cut.first,cut.last+1-cut.first);
        const auto station=[&](const PathEnd& end) {
            const auto anchor=end.Origin()+end.fixed->Anchor();
            const auto it=std::ranges::min_element(removed,{},[&](Point p) {
                return std::abs(p.x-anchor.x)+std::abs(p.y-anchor.y);
            });
            return std::size_t(cut.first)+(it-removed.begin());
        };
        const auto front=station(joins[0]),back=shared ? station(joins[1]) : front;
        before.inset_[1]=front+1-cut.first;
        after.inset_[0]=cut.last+1-back;
        // A shared node already has a physical datum. Its other arm
        // may approach across a rim, even at the same guide station.
        before.finishLevel_=shared ? Part(shared->section).EndLevel(shared->Begin()) : StationLevel(before,front);
        after.level_=shared ? Part(shared->section).EndLevel(shared->End()) : StationLevel(before,back);
    }
    before.exits_[1]=after.exits_[0]={};
    before.nodes_[1]=shared ? Part(shared->section).nodes_[shared->Begin()] : node;
    before.reasons_[1].clear();
    before.KeepGuide(0,cut.first);
    after.ends_[0]=joins[1];
    after.nodes_[0]=shared ? Part(shared->section).nodes_[shared->End()] : node;
    after.reasons_[0].clear();
    after.first_+=cut.last+1;
    after.KeepGuide(cut.last+1,after.Guide().size());
    after.id_=sections_.back().Id()+1;
    const auto removed=cut.last+1-cut.first;
    for (auto& route : routes_) {
        auto use=std::ranges::find(route,id,&PathUse::section);
        if (use==route.end()) continue;
        const bool back=use->reverse;
        const auto start=use->first;
        const auto end=start+before.Guide().size()+removed+after.Guide().size();
        PathUse next{after.id_,back,start};
        if (back) {
            use->first=end-before.Guide().size();
            use=route.insert(use,next);
        } else {
            next.first=end-after.Guide().size();
            use=route.insert(use+1,next)-1;
        }
        if (shared) {
            auto mid=*shared;
            mid.reverse^=back;
            mid.first=back ? end-mid.first-Part(mid.section).Guide().size() : start+mid.first;
            route.insert(use+1,mid);
        }
    }
    sections_.push_back(std::move(after));
    return sections_.back().Id();
}

std::pair<std::size_t,std::size_t> PathGraph::InsertPassage(std::size_t section,const PathFixture& image,Point origin,int datum)
{
    auto& path=Part(section);
    const auto guide=path.Guide();
    if (image.exitsMap) {
        const int end=path.Ends()[1].terminal==origin+image.Anchor();
        const auto& terminal=path.Ends()[end];
        const auto mouth=At(image.ports.front().seam,origin);
        const auto socket=Across(mouth);
        const auto index=std::ranges::find(guide,mouth.cell)-guide.begin();
        const auto next=index+(end ? -1 : 1);
        if (terminal.fixed || terminal.terminal!=origin+image.Anchor() || path.EndLevel(end)!=datum
            || index==int(guide.size()) || next<0 || next>=int(guide.size()) || guide[next]!=socket.cell
            || terminal.socket.facing!=socket.facing)
            throw std::runtime_error("exit span lost its original terminal or socket at ("+
                std::to_string(socket.cell.x)+","+std::to_string(socket.cell.y)+") section "+std::to_string(section));
        const auto count=end ? guide.size()-index : index+1;
        for (auto& route : routes_) for (auto& use : route)
            if (use.section==section && use.Begin()==end) use.first+=count;
        if (!end) path.first_+=count;
        path.KeepGuide(end ? 0 : index+1,end ? index : guide.size());
        path.ends_[end]={mouth.cell,socket,&image,0};
        return {path.nodes_[end],section};
    }
    std::array<PathEnd,2> joins;
    for (std::size_t i=0; i<joins.size(); ++i) {
        const auto mouth=At(image.ports.at(i).seam,origin);
        joins[i]={mouth.cell,Across(mouth),&image,i};
    }
    // Equal-level passages also have a native orientation. Match it
    // to the direction on the original section, without mirroring art.
    if (std::ranges::find(guide,joins[1].terminal)<std::ranges::find(guide,joins[0].terminal))
        std::swap(joins[0],joins[1]);
    const auto cut=AnchorCurveInsertion(guide,joins[0].terminal,joins[1].terminal,false);
    if (joins[0].Datum(path.Level())!=datum || !cut || !cut->first || cut->last+1>=int(guide.size())
        || guide[cut->first-1]!=joins[0].socket.cell || guide[cut->last+1]!=joins[1].socket.cell)
        throw std::runtime_error("passage cannot bind both arms of section "+std::to_string(section)
            +" at ("+std::to_string(joins[0].terminal.x)+","+std::to_string(joins[0].terminal.y)
            +") level "+std::to_string(path.Level())+" datum "+std::to_string(datum));
    for (const auto& frame : image.frames) if (ExcludedBy(path,origin+frame.offset))
        throw std::runtime_error("passage footprint outside the permitted path at ("
            +std::to_string(origin.x+frame.offset.x)+","+std::to_string(origin.y+frame.offset.y)+")");
    const auto node=nextNode_++;
    const auto next=Split(path.source_,section,*cut,node,joins);
    return {node,next};
}

PathGraph::Change PathGraph::ShareSection(const MapDomain& domain,const PathCurve& line,
    const PathCurve& incoming,std::array<Point,2> limits,std::span<const PathFixture> fixtures)
{
    // Both junctions have to fit before either cut is published. The
    // physical middle keeps the material and orientation of line.
    const auto a=line.Guide(),b=incoming.Guide();
    const auto id=line.Id(),otherId=incoming.Id();
    const auto target=line.source_,other=incoming.source_;
    if (std::ranges::find(a,limits[0])>std::ranges::find(a,limits[1])) std::swap(limits[0],limits[1]);
    const bool reverse=std::ranges::find(b,limits[0])>std::ranges::find(b,limits[1]);
    auto fixed=FixedNodes();
    struct Joint {
        CurveCut base,side;
        std::vector<PathEnd> joins;
    };
    std::array<Joint,2> plans;
    Change record{target,incoming.Ends()[0].terminal,"no compatible shared mouths",{}};
    record.other=other;
    std::array<Change,2> edits{record,record};
    for (int edge=0; edge<2; ++edge) {
        const int arm=edge^int(reverse);
        const int i=int(std::ranges::find(a,limits[edge])-a.begin());
        const int j=int(std::ranges::find(b,limits[edge])-b.begin());
        if (!i || !j || i+1>=int(a.size()) || j+1>=int(b.size())) return record;
        const std::array rays{LocalRay(line,i,-1),LocalRay(line,i,1),LocalRay(incoming,j,arm ? 1 : -1)};
        auto& edit=edits[edge];
        for (const auto& shape : fixtures) {
            const auto joins=BindMouths(shape,rays);
            if (joins.empty()) continue;
            std::array branch{joins[2],joins[edge^1]};
            if (arm) std::swap(branch[0],branch[1]);
            const auto base=JointCut(line,joins),side=JointCut(incoming,branch);
            if (!base || !side) continue;
            edit.origin=joins.front().Origin();
            edit.candidate=&shape;
            edit.first=int(line.first_)+base->first;
            edit.last=int(line.first_)+base->last;
            edit.otherFirst=int(incoming.first_)+side->first;
            edit.otherLast=int(incoming.first_)+side->last;
            edit.result=CheckJoint(domain,domain.fixtures.Established(),StationLevel(line,i),fixed,nextNode_+edge,rays,joins,nullptr);
            if (!edit.result.empty()) continue;
            plans[edge]={*base,*side,joins};
            fixed.push_back({nextNode_+edge,&shape,*edit.origin,StationLevel(line,i)});
            edit.result="shared";
            edit.applied=true;
            break;
        }
        if (plans[edge].joins.empty()) return edit;
    }
    const auto& left=plans[0];
    const auto& right=plans[1];
    const auto& first=plans[int(reverse)];
    const auto& last=plans[int(!reverse)];
    const int offset=left.base.last+1, begin=first.side.last+1;
    if (right.base.first<=offset || last.side.first<=begin
        || right.base.first-offset!=last.side.first-begin) return record;
    const int range=std::min(line.Range(),incoming.Range());
    const bool levelOnly=line.LevelOnly() || incoming.LevelOnly();
    const auto excluded=incoming.excluded_;
    const auto middle=Split(target,id,left.base,nextNode_++,left.joins);
    Split(target,middle,{right.base.first-offset,right.base.last-offset},nextNode_++,right.joins);
    auto& shared=Part(middle);
    shared.range_=range;
    shared.levelOnly_=levelOnly;
    shared.excluded_.insert(shared.excluded_.end(),excluded.begin(),excluded.end());
    const std::array outer{first.joins.back(),last.joins.back()};
    Split(other,otherId,{first.side.first,last.side.last},shared.nodes_[0],outer,
        PathUse{middle,reverse,std::size_t(begin)});
    changes_.push_back(edits[0]);
    return edits[1];
}

PathGraph::Change PathGraph::InsertJunction(const MapDomain& domain,Proposal& proposal,
    std::span<const PathFixture> fixtures)
{
    const auto target=proposal.target;
    if (target>=routes_.size()) throw std::runtime_error("unknown branch target route");
    const auto& route=routes_[target];
    auto* arm=std::get_if<PathCurve>(&proposal.incoming);
    const auto* other=std::get_if<std::size_t>(&proposal.incoming);
    const auto& original=arm ? *arm : Part(routes_[*other].front().section);
    Change change{target,original.Ends()[0].terminal,"no compatible native ports",{}};
    if (other) change.other=*other;
    // A previous insertion can move either contact into a new entity.
    // Resolve both against the current graph before taking any references.
    std::optional<std::size_t> upgrade;
    const auto* base=Locate(target,proposal.contact);
    if (arm && route.size()>1) {
        const auto& source=originals_.at(target);
        const auto contact=source.Project(arm->Entry());
        base=contact ? Locate(target,source.Guide()[*contact]) : nullptr;
        for (std::size_t i=0; i+1<route.size(); ++i) {
            const auto& part=Part(route[i].section);
            const auto& retained=part.Ends()[route[i].End()];
            const auto overlap=JointOverlap(domain,source,retained,*arm,fixtures);
            const bool onCut=contact && std::size_t(*contact)>=route[i].first+part.Guide().size()
                && std::size_t(*contact)<route[i+1].first;
            if (!onCut && !overlap) continue;
            base=&part;
            upgrade=i;
            change.overlap=overlap;
            break;
        }
    }
    const auto* crossing=arm ? arm : Locate(*other,proposal.contact);
    if (!base || !crossing || base==crossing) return change;
    const auto& line=*base;
    const auto& incoming=*crossing;
    const auto id=line.Id();
    if (line.Closed() || incoming.Closed()) return change;
    // Through routes already met at a common level. A branch has only
    // its remote end until the joint's two native mouths are known.
    if (other && proposal.contact) {
        if (const auto end=CommonEnd(line.Guide(),incoming.Guide(),*proposal.contact)) {
            const std::array limits{*proposal.contact,*end};
            if (line.Profile().lanes<incoming.Profile().lanes)
                return ShareSection(domain,incoming,line,limits,fixtures);
            return ShareSection(domain,line,incoming,limits,fixtures);
        }
    }
    const auto node=upgrade ? line.nodes_[route[*upgrade].End()] : nextNode_+(arm ? 1 : 0);
    std::vector<JointArm> arms;
    if (upgrade) {
        for (const auto& path : sections_) for (int end=0; end<2; ++end)
            if (path.nodes_[end]==node) arms.push_back({path,path.Ends()[end].Mouth(),end});
    } else {
        for (auto ray : IncidentArms(line,proposal.contact,arm)) arms.push_back(ray);
    }
    if (arm) arms.push_back({incoming,incoming.Entry()});
    else for (auto ray : IncidentArms(incoming,proposal.contact)) arms.push_back(ray);
    const auto fixed=FixedNodes();
    const auto* site=other ? Site(target,*other) : nullptr;
    if (site && proposal.contact==site->at) fixtures={site->shape,1};
    else site=nullptr;
    std::optional<Change> firstConflict;
    for (const auto& shape : fixtures) {
        const auto joins=BindMouths(shape,arms);
        if (joins.empty()) continue;
        const auto across=std::span(joins).last(other ? 2 : 1);
        std::vector<Point> branch;
        if (arm) {
            const auto start=arm->Entry(),finish=joins.back().socket;
            if (upgrade) {
                const auto delta=finish.cell-start.cell;
                const auto step=GridStep(start.facing);
                if (!change.overlap && delta.x*step.y!=delta.y*step.x) continue;
            }
            branch=PathCurve::OpenGuide(start,finish);
            if (branch.empty()) continue;
        } else {
            const auto cut=JointCut(incoming,across);
            if (!cut) continue;
            change.otherFirst=cut->first;
            change.otherLast=cut->last;
        }
        if (!upgrade) {
            const auto cut=JointCut(line,joins);
            if (!cut) continue;
            change.first=cut->first;
            change.last=cut->last;
        } else {
            change.first=int(route[*upgrade].first+line.Guide().size());
            change.last=int(route[*upgrade+1].first)-1;
        }
        if (arm && (upgrade ? line.EndLevel(route[*upgrade].End()) : StationLevel(line,change.first))!=arm->Level()) {
            change.result="branch meets a different elevation";
            continue;
        }
        change.origin=joins.front().Origin();
        if (site && *change.origin!=site->origin) throw std::runtime_error("road junction left the declared position");
        change.candidate=&shape;
        change.result=CheckJoint(domain,domain.fixtures.Established(),upgrade ? line.EndLevel(route[*upgrade].End()) :
            StationLevel(line,change.first),fixed,node,arms,joins,arm ? &arm->Ends()[0] : nullptr);
        if (!change.result.empty()) {
            if (!firstConflict) firstConflict=change;
            continue;
        }

        // Every affected interval has been verified. Keep IDs, not references
        // into sections_, across the publication of the first split.
        const auto incomingId=incoming.Id();
        const CurveCut local{change.first,change.last}, second{change.otherFirst,change.otherLast};
        if (upgrade) {
            for (std::size_t i=0; i+across.size()<arms.size(); ++i)
                Part(arms[i].path.Id()).ends_[arms[i].boundEnd]=joins[i];
        } else {
            change.first+=int(line.first_);
            change.last+=int(line.first_);
            if (other) {
                change.otherFirst+=int(incoming.first_);
                change.otherLast+=int(incoming.first_);
            }
            Split(target,id,local,node,joins);
        }
        if (other) {
            Split(*other,incomingId,second,node,across);
        } else {
            arm->guide_=std::move(branch);
            arm->id_=sections_.back().Id()+1;
            arm->source_=routes_.size();
            arm->nodes_={nextNode_++,node};
            arm->ends_[1]=joins.back();
            routes_.push_back({{arm->id_}});
            originals_.push_back(*arm);
            sections_.push_back(std::move(*arm));
        }
        if (!upgrade) ++nextNode_;
        change.result="connected";
        change.applied=true;
        return change;
    }
    return firstConflict.value_or(change);
}

// A withdrawal is an edit on the unconfirmed graph. Discard private
// pieces, remove redundant two-mouth junctions, and recover their original
// guide intervals. No ordinary piece is chosen or probed here.
bool PathGraph::Withdraw(std::size_t route)
{
    if (route>=routes_.size() || routes_[route].empty() || !proposals_.empty()) return false;
    for (std::size_t i=0; i<routes_.size(); ++i)
        if (!routes_[i].empty() && originals_[i].via_==route) return false;
    std::map<std::size_t,std::vector<std::size_t>> users;
    for (std::size_t i=0; i<routes_.size(); ++i) if (i!=route)
        for (const auto& use : routes_[i]) users[use.section].push_back(i);

    std::map<std::size_t,std::size_t> degree;
    for (const auto& part : sections_) if (users.contains(part.Id()))
        for (const auto node : part.nodes_) ++degree[node];
    std::set<std::size_t> released;
    for (const auto& stamp : FixedNodes()) {
        const auto count=degree[stamp.node];
        if (!count || count==stamp.shape->ports.size()) continue;
        if (services_.contains(route) && originals_[route].Ends()[1].fixed==stamp.shape
            && stamp.shape->IsSpan()) continue;
        if (count!=2) return false; // Remaining obligations would leave a free mouth.
        released.insert(stamp.node);
    }

    std::vector<PathRoute> routes(routes_.size());
    std::map<std::size_t,PathCurve> kept;
    for (std::size_t i=0; i<routes_.size(); ++i) if (i!=route) {
        const auto& path=routes_[i];
        for (std::size_t j=0; j<path.size(); ++j) {
            const auto first=path[j];
            const auto& head=Part(first.section);
            const auto entry=head.nodes_[first.Begin()];
            if (released.contains(entry)) return false;
            const auto& owners=users.at(first.section);
            auto id=first.section;
            while (released.contains(Part(path[j].section).nodes_[path[j].End()])) {
                if (++j==path.size() || users.at(path[j].section)!=owners) return false;
                id=std::min(id,path[j].section);
            }
            const auto last=path[j];
            const auto& tail=Part(last.section);
            const auto exit=tail.nodes_[last.End()];
            auto [where,fresh]=kept.try_emplace(id,head);
            auto& part=where->second;
            if (fresh) {
                if (first.section!=last.section || part.source_==route) {
                    const auto& original=originals_[i];
                    const auto past=last.first+tail.Guide().size();
                    if (past>original.Guide().size()) return false;
                    part=original;
                    part.id_=id;
                    part.source_=i;
                    part.first_=first.first;
                    part.KeepGuide(first.first,past);
                    part.nodes_={entry,exit};
                    part.inset_={head.inset_[first.Begin()],tail.inset_[last.End()]};
                    part.level_=head.EndLevel(first.Begin());
                    part.finishLevel_=tail.EndLevel(last.End());
                    part.ends_={head.Ends()[first.Begin()],tail.Ends()[last.End()]};
                    part.reasons_={head.reasons_[first.Begin()],tail.reasons_[last.End()]};
                }
                part.excluded_.clear();
                part.range_=originals_[part.source_].Range();
                part.levelOnly_=false;
                for (const auto user : owners) {
                    const auto& owner=originals_[user];
                    part.range_=std::min(part.range_,owner.Range());
                    part.levelOnly_|=owner.LevelOnly();
                    part.excluded_.insert(part.excluded_.end(),owner.excluded_.begin(),owner.excluded_.end());
                }
                for (const auto& end : part.Ends())
                    if (end.fixed && end.Material()!=part.Profile().family) return false;
            }
            const PathUse use{id,part.nodes_[0]!=entry,first.first};
            if (part.nodes_[use.Begin()]!=entry || part.nodes_[use.End()]!=exit) return false;
            routes[i].push_back(use);
        }
    }
    std::vector<PathCurve> parts;
    for (auto& [id,part] : kept) parts.push_back(std::move(part));
    changes_.push_back({route,originals_[route].Ends()[0].terminal,"withdrawn",{}});
    routes_.swap(routes);
    sections_.swap(parts);
    ReleaseService(route);
    return true;
}

void PathGraph::Confirm(const HeightField& ground,std::span<const MapCell> committed) const
{
    const auto level=[&](Point at) {
        return committed.empty() ? ground.Level(at) : int(committed[ground.Index(at)].elevation);
    };
    // Every elevation change must now be inside a fixed passage. An
    // ordinary arm cannot adopt a different height at its far socket.
    for (const auto& part : sections_)
        if (part.Level()!=part.EndLevel(1))
            throw std::runtime_error("route cannot reach the demanded terminal elevation on section "+std::to_string(part.Id()));
    std::map<Point,std::size_t> fixed;
    std::set<std::pair<std::size_t,std::size_t>> sockets;
    for (const auto& stamp : FixedNodes()) {
        for (const auto& frame : stamp.shape->frames) {
            const auto at=stamp.origin+frame.offset;
            if (!ground.Contains(at)) continue;
            const auto [owner,inserted]=fixed.emplace(at,stamp.node);
            const int required=stamp.level+frame.elevation;
            if (!inserted || (!stamp.shape->IsGrade() && level(at)!=required)) {
                const std::string kind=stamp.shape->IsStop() ? "terminal" : "junction";
                const auto cause=inserted ? " required-level="+std::to_string(required)
                    +" region-level="+std::to_string(level(at)) : " conflicts-with="+std::to_string(owner->second);
                throw std::runtime_error("invalid native "+kind+" footprint at ("+std::to_string(at.x)+","
                    +std::to_string(at.y)+") node="+std::to_string(stamp.node)+cause);
            }
        }
        for (std::size_t port=0; port<stamp.shape->ports.size(); ++port) sockets.emplace(stamp.node,port);
    }
    for (const auto& path : sections_) for (int i=0; i<2; ++i) {
        const auto& end=path.Ends()[i];
        if ((!end.fixed || !end.fixed->IsGrade()) && level(end.terminal)!=path.Level())
            throw std::runtime_error("terminal level disagrees with its region");
        if (!end.fixed) continue;
        if (end.Material()!=path.Profile().family || end.Mouth()!=Across(end.socket)
            || !sockets.erase({path.nodes_[i],end.port})) throw std::runtime_error("reversed or duplicate native socket");
        auto blocked=end.socket.cell;
        if (!CheckMouth(ground,end.socket,path.Profile().lanes,[&](Point at) {
            blocked=at;
            return !fixed.contains(at) && !ExcludedBy(path,at) && level(at)==path.Level();
        })) throw std::runtime_error("blocked terminal seam at ("+std::to_string(blocked.x)+","+std::to_string(blocked.y)+")");
    }
    if (!sockets.empty()) throw std::runtime_error("unused path fixture mouth");
    std::set<std::size_t> referenced;
    for (std::size_t id=0; id<routes_.size(); ++id) {
        const auto& route=routes_[id];
        std::set<std::size_t> visited;
        if (route.empty()) continue;
        const auto& source=originals_.at(id);
        if (source.via_) {
            const auto& through=routes_.at(*source.via_);
            if (std::ranges::none_of(route,[&](const PathUse& use) {
                return std::ranges::find(through,use.section,&PathUse::section)!=through.end();
            })) throw std::runtime_error("missing required shared segment");
        }
        const auto last=route.back();
        for (int end=0; end<2; ++end) {
            const auto use=end ? last : route.front();
            const auto& part=Part(use.section);
            const auto k=end^use.Begin();
            if (part.Level()!=source.EndLevel(end))
                throw std::runtime_error("route cannot reach the demanded terminal elevation");
            const auto& actual=part.Ends()[k];
            const auto& goal=source.Ends()[end];
            const bool exit=actual.fixed && actual.fixed->exitsMap;
            const auto limit=use.first+(end ? part.Guide().size() : 0);
            if (exit) {
                const auto line=source.Guide();
                const auto step=GridStep(goal.socket.facing);
                const auto missing=end ? line.subspan(limit) : line.first(limit);
                if (goal.fixed || goal.terminal!=actual.Origin()+actual.fixed->Anchor() || missing.empty()
                    || actual.socket.facing!=goal.socket.facing || ground.Contains(goal.terminal+step))
                    throw std::runtime_error("exit span changed the original goal");
                auto at=actual.terminal;
                for (std::size_t i=0; i<missing.size(); ++i,at=at+step)
                    if (missing[end ? i : missing.size()-1-i]!=at)
                        throw std::runtime_error("exit span left the original guide");
            } else if (limit!=(end ? source.Guide().size() : 0))
                throw std::runtime_error("missing original route interval");
            if (part.nodes_[k]!=source.nodes_[end] || (!exit && actual.socket!=goal.socket)
                || part.reasons_[k]!=source.reasons_[end] || part.Ends()[k].IsStop()!=!source.reasons_[end].empty())
                throw std::runtime_error("route endpoint or terminal permit changed");
        }
        for (std::size_t i=0; i<route.size(); ++i) {
            const auto here=route[i];
            if (source.LevelOnly() && (Part(here.section).Level()!=source.Level()
                || Part(here.section).EndLevel(1)!=source.Level()))
                throw std::runtime_error("route left its required travel level");
            if (!visited.insert(here.section).second) throw std::runtime_error("repeated section on one route");
            referenced.insert(here.section);
            if (!i) continue;
            const auto prev=route[i-1];
            const auto& a=Part(prev.section);
            const auto& b=Part(here.section);
            const auto& end=a.Ends()[prev.End()];
            if (prev.first+a.Guide().size()>here.first || a.nodes_[prev.End()]!=b.nodes_[here.Begin()]
                || !end.fixed || !end.fixed->Connects(end.port,b.Ends()[here.Begin()].port))
                throw std::runtime_error("missing path fixture transit");
        }
    }
    if (referenced.size()!=sections_.size()) throw std::runtime_error("unreferenced path section");
}

}
