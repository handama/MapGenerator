#include "GroundBridge.h"
#include "TerrainRules/BoundaryWindows.h"

#include <algorithm>
#include <stdexcept>

namespace NewGenerator
{
// A walking request and its optional road arms have distinct endpoints.
// Only a served bank contributes a road socket to the physical bridge.
void PathGraph::BindAccess(std::size_t request,PathBridge& link,LocalWalkGraph& ground,const CliffRules& rules,
    std::vector<bool>* occupied)
{
    const auto& span=link.span;
    const auto& goal=access_.at(request);
    if (!link.optional || link.passage.ports.size()!=2
        || std::ranges::find(accessLinks_,&link)!=accessLinks_.end())
        throw std::logic_error("invalid access binding");
    const auto corridor=goal.Guide();
    // Outer wet lanes can extend the deck past the end of a walking
    // guide. Follow its original bank contacts, even in that case.
    // An imported span has only the two physical sockets.
    const auto start=link.banks[0].from,finish=link.banks[1].to;
    const auto station=[&](Point bank,const PathMouth& m) {
        return std::ranges::find(corridor,start!=finish ? bank : span.first+m.seam.cell);
    };
    const auto a=station(std::min(start,finish),link.passage.ports.front());
    const auto b=station(std::max(start,finish),link.passage.ports.back());
    if (a==corridor.end() || b==corridor.end()) throw std::runtime_error("access crossing missed its guide");
    const bool reverse=b<a;
    link.node=nextNode_++;
    accessLinks_.push_back(&link);
    // Footprint checks resolve the proposed mouth through PathEnd::fixed.
    // Retain both surveyed sockets until the accepted arms have been numbered.
    std::vector<PathMouth> served;
    for (int side=0; side<2; ++side) {
        const int target=side^int(reverse);
        const auto& source=goal.Ends()[target];
        auto& reason=link.unserved[side];
        if (!source.IsStop()) {
            reason="not-requested";
            continue;
        }
        const auto landing=span.Landing(side ? span.Length() : 0);
        const auto allowed=[&](Point p) {
            return ground.Domain().Contains(p) && ground.Level(ground.Index(p))==landing.z
                && (!occupied || !(*occupied)[ground.Index(p)]) && std::ranges::find(goal.Excluded(),p)==goal.Excluded().end();
        };
        bool direct=true;
        for (int lane=-1; lane<=1; ++lane) {
            const auto [x,y]=landing.ApronCell(lane);
            if (!allowed({x,y})) direct=false;
        }
        const auto& candidate=link.passage.ports[side];
        const auto mouth=At(candidate.seam,span.first);
        PathEnd end{mouth.cell,Across(mouth),&link.passage,static_cast<std::size_t>(side)};
        if (!direct) {
            std::optional<PathEnd> stop;
            for (int gap=1; gap<=4 && !stop; ++gap) {
                const auto at=PathEnd::Stop(ground.Domain(),rules.PathFixtures(),goal.Profile().family,mouth,allowed,gap);
                if (!at || !allowed(at->socket.cell)) continue;
                const Point apron{landing.x,landing.y};
                if (ground.Measure(apron,at->terminal).status==LocalWalkGraph::Status::Reached) stop=at;
            }
            if (!stop) {
                reason="no-reachable-stop";
                continue;
            }
            end=*stop;
        }
        auto guide=PathCurve::OpenGuide(source.socket,end.socket);
        if (guide.empty()) {
            reason="incompatible-sockets";
            continue;
        }

        PathCurve arm(sections_.empty() ? 0 : sections_.back().Id()+1,goal.Profile());
        arm.source_=routes_.size();
        arm.level_=span.level;
        arm.ends_={source,end};
        arm.reasons_[0]=goal.reasons_[target];
        arm.guide_=std::move(guide);
        arm.excluded_=goal.excluded_;
        arm.range_=goal.range_;
        if (occupied) {
            // A late arm can claim free ground only. Never edit, re-cut or
            // re-pave a confirmed route in order to fit an optional link.
            std::vector<Point> claim;
            const auto take=[&](Point p) { if (ground.Domain().Contains(p)) claim.push_back(p); };
            claim.push_back(source.socket.cell);
            arm.VisitFootprint(rules,take);
            for (const auto& tip : arm.ends_) if (tip.IsStop())
                for (const auto& frame : tip.fixed->frames) take(tip.Origin()+frame.offset);
            if (const auto at=std::ranges::find_if_not(claim,allowed); at!=claim.end()) {
                reason="occupied ("+std::to_string(at->x)+","+std::to_string(at->y)+")";
                continue;
            }
            for (const auto p : claim) (*occupied)[ground.Index(p)]=true;
        }
        arm.nodes_={nextNode_++,direct ? link.node : nextNode_++};
        if (direct) {
            arm.ends_[1].port=served.size();
            served.push_back(candidate);
        } else {
            arm.reasons_[1]="bank-service";
            link.nearby[side]=end;
        }
        services_.emplace(routes_.size(),Service{&link,side});
        // Initial originals are captured by PlanLinks. A later arm
        // appends a route without re-cutting any existing section.
        if (occupied) originals_.push_back(arm);
        routes_.push_back({{arm.Id()}});
        sections_.push_back(std::move(arm));
    }
    link.passage.ports=std::move(served);
}

// The bank group is already fixed. A level three-lane crossing can
// carry a highway only when BOTH banks admit complete, independent arms.
// The two materials share the axis and the same physical landing rows.
// Don't move a mouth, edit a coast, or open another passage for service.
void PathGraph::ServeIslandLinks(TerrainPlan& terrain,PathBridges& bridges,std::set<Point>& clearance,
    const CliffRules& rules,int density,std::uint32_t seed)
{
    auto& map=terrain.levels;
    const auto& profile=CliffRules::Highway();
    const auto surface=[&](Point p){return ReadBoundaryCell(map,terrain.wet,p);};
    bool changed=false;
    for (auto& link : bridges.spans) {
        const auto& deck=link.span;
        if (!link.symmetryGroup || !link.optional || !link.fixture || !link.passage.ports.empty() ||
            deck.paved || deck.elevated || !deck.Repairable() ||
            int(CoordinateHash(deck.first.x,deck.first.y,seed)%100)>=density) continue;
        auto paved=link;
        paved.span.paved=true;
        if (!paved.span.ValidExtent()) continue;
        paved.passage=paved.span.Passage();
        auto adjacent=map.fixtures;
        adjacent.Erase(*link.fixture);
        const auto& other=adjacent.All();
        auto declaration=paved.Declaration(rules,map,surface);
        if (other.PlacementConflict(map,declaration)) continue;
        const auto free=[&](Point p) {
            return map.InsideLocalSize(p,deck.level) && !clearance.contains(p) &&
                !other.Blocks(p) && !other.apron.contains(p) && !other.landings.contains(p) &&
                !other.overhead.contains(p) && !surface(p).waterOwner && map.Level(p)==deck.level;
        };
        std::vector<PathCurve> arms;
        FixedSpace space;
        for (std::size_t side=0;side<2;++side) {
            const auto mouth=At(paved.passage.ports[side].seam,deck.first);
            const auto step=GridStep(mouth.facing);
            const auto section=rules.CrossSection(profile.family,step);
            const auto full=[&](Point p) {
                return std::ranges::all_of(section,[&](Point offset){return free(p+offset);});
            };
            // The two terminal approaches must fit in the same dry run.
            // Project the real end cap, including its outermost subcells.
            std::optional<PathEnd> stop;
            auto station=mouth.cell+step;
            for (int run=0;full(station);station=station+step,++run) {
                if (run<2*CliffPortApproach) continue;
                const auto terminal=PathEnd::Stop(map,rules.PathFixtures(),profile.family,
                    {station,mouth.facing^2,CliffPort::Center},free);
                if (terminal && full(terminal->socket.cell)) stop=terminal;
            }
            if (!stop) break;
            const PathEnd end{mouth.cell,Across(mouth),&paved.passage,side};
            PathCurve arm((sections_.empty() ? 0 : sections_.back().Id()+1)+side,profile);
            arm.source_=routes_.size()+side;
            arm.ends_={*stop,end};
            arm.level_=deck.level;
            arm.reasons_[0]="bank-service";
            arm.guide_=PathCurve::OpenGuide(arm.Entry(),arm.Exit());
            if (arm.guide_.empty()) break;
            arm.VisitFootprint(rules,[&](Point p){ space.Occupy(p); });
            for (const auto& frame : stop->fixed->frames) space.Occupy(stop->Origin()+frame.offset);
            arms.push_back(std::move(arm));
        }
        if (arms.size()!=2 || !std::ranges::all_of(space.body,free) || other.PlacementConflict(map,space)) continue;
        link=std::move(paved);
        link.unserved={};
        map.fixtures.Set(*link.fixture,std::move(declaration));
        clearance.insert(space.body.begin(),space.body.end());
        for (auto& arm : arms) {
            arm.ends_[1].fixed=&link.passage;
            arm.nodes_={nextNode_++,link.node};
            services_.emplace(arm.source_,Service{&link,int(arm.ends_[1].port)});
            routes_.push_back({{arm.Id()}});
            originals_.push_back(arm);
            sections_.push_back(std::move(arm));
        }
        changed=true;
    }
    if (changed) DeclareNodes(map);
}

// An optional arm has exactly one bank. Release only that socket and
// remap the surviving arm, including any sections created by a cut.
void PathGraph::ReleaseService(std::size_t route)
{
    const auto service=services_.find(route);
    if (service==services_.end()) return;
    const auto [link,side]=service->second;
    services_.erase(service);
    link->unserved[side]="withdrawn";
    if (link->nearby[side]) {
        link->nearby[side].reset();
        return;
    }
    auto& image=link->passage;
    const auto port=originals_[route].Ends()[1].port;
    image.ports.erase(image.ports.begin()+port);
    const auto adjust=[&](PathCurve& part) {
        for (auto& end : part.ends_) if (end.fixed==&image) {
            if (end.port>port) --end.port;
            else if (end.port==port) end.fixed=nullptr;
        }
    };
    for (auto& part : sections_) adjust(part);
    for (auto& part : originals_) adjust(part);
}
}
