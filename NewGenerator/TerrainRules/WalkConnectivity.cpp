#include "WalkConnectivity.h"
#include "BoundaryRules.h"
#include "../ContourSolver.h"

#include <algorithm>
#include <ostream>

namespace NewGenerator
{
WalkConnectivity::WalkConnectivity(const HeightField& ground,const CurveRegionValues& wet,const TerrainDraft& fixed,
    std::span<const RampPlacement> ramps,std::span<const MainCliffAccess> links)
    : ground_(ground),fixed_(fixed)
{
    if (links.empty()) return;
    levels_.assign(fixed.keyFrames.size(),HeightField::Outside);
    parents_.resize(levels_.size());
    seen_.resize(levels_.size());
    searchSide_.resize(levels_.size());
    neighbors_.resize(levels_.size());
    crossings_.resize(levels_.size());
    changedCells_.resize(levels_.size());
    cutSide_.resize(levels_.size());
    for (int y=0; y<ground_.Extent(); ++y) for (int x=0; x<ground_.Extent(); ++x) {
        const Point at{x,y};
        if (!ground_.Contains(at)) continue;
        const auto index=ground_.Index(at);
        for (std::size_t d=0; d<Direction.size(); ++d) {
            const auto near=at+Direction[d];
            neighbors_[index][d]=ground_.Contains(near) ? static_cast<int>(ground_.Index(near)) : -1;
        }
        if (fixed.keyFrames[index]) {
            if (fixed.supportsShoreApron[index] && fixed.walkableFrames[index])
                levels_[index]=Level(at,fixed.cells[index].elevation);
        } else levels_[index]=Level(at,GroundLevel({ground_.Level(at),wet.empty() ? 0 : wet[index]}));
    }
    for (const auto& ramp : ramps) if (RampWalkInsideLocalSize(ground_,ramp)) {
        const auto upper=static_cast<int>(ground_.Index(ramp.origin+ramp.shape->upperLanding));
        const auto lower=static_cast<int>(ground_.Index(ramp.origin+ramp.shape->lowerLanding));
        crossings_[upper].push_back(lower);
        crossings_[lower].push_back(upper);
    }
    // A link already broken by the draft needs to be diagnosed at the
    // final access check. It must not reject every unrelated window.
    for (const auto& link : links) {
        std::vector<int> route;
        if (FindPath(link,route)) {
            links_.push_back(link);
            witnesses_.push_back(std::move(route));
        } else missingAtStart_.push_back(link);
    }
    candidateWitnesses_.resize(links_.size());
    recheckedLinks_.reserve(links_.size());
}

int WalkConnectivity::GroundLevel(BoundarySurfaceCell cell)
{
    return cell.waterOwner ? HeightField::Outside : cell.level;
}

int WalkConnectivity::FrameLevel(const CliffFrame& frame,int datum)
{
    return IsWalkableBoundaryFrame(frame) ? datum+frame.elevation : HeightField::Outside;
}

void WalkConnectivity::AddGroundChange(Changes& proposed,Point at,BoundarySurfaceCell cell) const
{
    if (!fixed_.keyFrames[ground_.Index(at)]) proposed[at]=GroundLevel(cell);
}

int WalkConnectivity::Level(Point at,int proposed) const
{
    return proposed!=HeightField::Outside && ground_.InsideLocalSize(at,proposed) ? proposed : HeightField::Outside;
}

bool WalkConnectivity::FindPath(const MainCliffAccess& link,std::vector<int>& route)
{
    ++pathChecks_;
    route.clear();
    exhaustedSide_.reset();
    const int upper=static_cast<int>(ground_.Index(link.upper));
    const int lower=static_cast<int>(ground_.Index(link.lower));
    if (levels_[upper]==HeightField::Outside || levels_[lower]==HeightField::Outside) return false;
    if (upper==lower) { route.push_back(upper); return true; }
    if (++traversal_==0) {
        std::ranges::fill(seen_,0);
        ++traversal_;
    }
    const auto push=[&](int at,int parent,unsigned char side) {
        seen_[at]=traversal_;
        searchSide_[at]=side;
        parents_[at]=parent;
        frontiers_[side].push_back(at);
    };
    const auto markPath=[&](int at) {
        for (;;) {
            route.push_back(at);
            if (at==parents_[at]) break;
            at=parents_[at];
        }
    };
    for (auto& frontier : frontiers_) frontier.clear();
    push(upper,upper,0);
    push(lower,lower,1);
    std::array<std::size_t,2> read{};
    while (read[0]<frontiers_[0].size() && read[1]<frontiers_[1].size()) {
        // A cut next to either endpoint can be proved by exhausting its
        // smaller component. There is no need to flood the other side.
        const auto side=static_cast<unsigned char>(frontiers_[0].size()-read[0]>frontiers_[1].size()-read[1]);
        const int at=frontiers_[side][read[side]++];
        ++expandedCells_;
        const auto visit=[&](int peer) {
            if (seen_[peer]!=traversal_) { push(peer,at,side); return false; }
            if (searchSide_[peer]==side) return false;
            markPath(at);
            markPath(peer);
            return true;
        };
        for (const auto peer : neighbors_[at]) {
            if (peer>=0 && levels_[peer]==levels_[at] && visit(peer)) return true;
        }
        for (const auto peer : crossings_[at]) {
            if (levels_[peer]!=HeightField::Outside && visit(peer)) return true;
        }
    }
    exhaustedSide_=static_cast<unsigned char>(read[0]!=frontiers_[0].size());
    return false;
}

bool WalkConnectivity::TouchesChanges(const std::vector<int>& route) const
{
    return std::ranges::any_of(route,[&](int at) { return changedCells_[at]; });
}

void WalkConnectivity::ClearChanges(const Changes& changes)
{
    for (const auto& entry : changes) changedCells_[ground_.Index(entry.first)]=false;
}

bool WalkConnectivity::EdgeOpen(WalkEdge edge) const
{
    return levels_[edge.a]!=HeightField::Outside && levels_[edge.b]!=HeightField::Outside
        && (edge.ramp || levels_[edge.a]==levels_[edge.b]);
}

void WalkConnectivity::RememberCut(std::size_t link,const Changes& changed)
{
    if (!exhaustedSide_) return;
    cutLink_=link;
    std::fill(cutSide_.begin(),cutSide_.end(),false);
    for (const int at : frontiers_[*exhaustedSide_]) cutSide_[at]=true;
    baseCutCrossings_.clear();
    // The rejected graph had no crossing of this cut. Every crossing
    // in the restored graph must therefore touch a changed vertex.
    for (const auto& [at,level] : changed) {
        const int cell=static_cast<int>(ground_.Index(at));
        const auto add=[&](int peer,bool ramp) {
            if (cutSide_[cell]!=cutSide_[peer] && EdgeOpen({cell,peer,ramp}))
                baseCutCrossings_.push_back({cell,peer,ramp});
        };
        for (const int peer : neighbors_[cell]) if (peer>=0) add(peer,false);
        for (const int peer : crossings_[cell]) add(peer,true);
    }
}

bool WalkConnectivity::CutStillClosed(const Changes& proposed) const
{
    const int extent=ground_.Extent();
    const auto levelAt=[&](int index) {
        const Point at{index%extent,index/extent};
        const auto edit=proposed.find(at);
        return edit==proposed.end() ? levels_[index] : Level(at,edit->second);
    };
    const auto crosses=[&](WalkEdge edge) {
        if (cutSide_[edge.a]==cutSide_[edge.b]) return false;
        const int a=levelAt(edge.a), b=levelAt(edge.b);
        return a!=HeightField::Outside && b!=HeightField::Outside && (edge.ramp || a==b);
    };
    if (std::ranges::any_of(baseCutCrossings_,crosses)) return false;
    // All other cut edges were closed in the accepted graph. Only an
    // edit incident to such an edge can open it in this candidate.
    for (const auto& [at,level] : proposed) {
        const int cell=static_cast<int>(ground_.Index(at));
        if (levels_[cell]==Level(at,level)) continue;
        for (const int peer : neighbors_[cell]) if (peer>=0 && crosses({cell,peer,false})) return false;
        for (const int peer : crossings_[cell]) if (crosses({cell,peer,true})) return false;
    }
    return true;
}

std::optional<MainCliffAccess> WalkConnectivity::RejectKnownCut(const Changes& proposed)
{
    if (!cutLink_ || !CutStillClosed(proposed)) return {};
    ++disconnectedCandidates_;
    ++reusedCuts_;
    lastDisconnected_=cutLink_;
    return links_[*cutLink_];
}

std::optional<MainCliffAccess> WalkConnectivity::Accept(const Changes& proposed,Changes& previous)
{
    if (const auto disconnected=RejectKnownCut(proposed)) return disconnected;
    for (const auto& [at,level] : proposed) {
        const auto index=ground_.Index(at);
        const int next=Level(at,level);
        if (next==levels_[index]) continue;
        previous.emplace(at,levels_[index]);
        levels_[index]=next;
        changedCells_[index]=true;
    }
    recheckedLinks_.clear();
    // A verified route remains valid as long as its vertices keep their
    // walkable levels. Check only links whose own route the edit touches.
    const auto recheck=[&](std::size_t index) {
        const auto& route=witnesses_[index];
        if (!route.empty() && !TouchesChanges(route)) return true;
        if (!FindPath(links_[index],candidateWitnesses_[index])) return false;
        recheckedLinks_.push_back(index);
        return true;
    };
    const auto rejected=[&](std::size_t index) {
        ++disconnectedCandidates_;
        lastDisconnected_=index;
        for (const auto& [at,level] : previous) levels_[ground_.Index(at)]=level;
        RememberCut(index,previous);
        ClearChanges(previous);
        previous.clear();
        return links_[index];
    };
    if (lastDisconnected_ && !recheck(*lastDisconnected_)) return rejected(*lastDisconnected_);
    for (std::size_t i=0; i<links_.size(); ++i) {
        if (lastDisconnected_ && i==*lastDisconnected_) continue;
        if (!recheck(i)) return rejected(i);
    }
    if (!recheckedLinks_.empty()) ++acceptedReroutes_;
    if (!previous.empty()) cutLink_.reset();
    for (const auto index : recheckedLinks_) witnesses_[index].swap(candidateWitnesses_[index]);
    ClearChanges(previous);
    return {};
}

void WalkConnectivity::Undo(const Changes& previous)
{
    if (previous.empty()) return;
    cutLink_.reset();
    for (const auto& [at,level] : previous) {
        const auto index=ground_.Index(at);
        changedCells_[index]=levels_[index]!=level;
        levels_[index]=level;
    }
    for (auto& route : witnesses_) if (TouchesChanges(route)) route.clear();
    ClearChanges(previous);
}

void WalkConnectivity::Report(std::ostream& output,std::span<const int> actual) const
{
    output << "accepted-reroutes\t" << acceptedReroutes_ << "\nrejected-disconnections\t" << disconnectedCandidates_ << '\n';
    output << "path-checks\t" << pathChecks_ << "\nexpanded-cells\t" << expandedCells_ << '\n';
    output << "reused-cuts\t" << reusedCuts_ << '\n';
    for (const auto& link : missingAtStart_)
        output << "confirmed-disconnected\t" << link.contour << '\t' << link.upper.x << '\t' << link.upper.y
            << '\t' << link.lower.x << '\t' << link.lower.y << '\n';
    if (actual.empty()) return;
    const int extent=ground_.Extent();
    std::vector<bool> onRoute(levels_.size());
    for (const auto& route : witnesses_) for (const auto at : route) onRoute[at]=true;
    for (std::size_t i=0; i<onRoute.size(); ++i) if (onRoute[i]) {
        const Point at{static_cast<int>(i%extent),static_cast<int>(i/extent)};
        if (levels_[i]!=Level(at,actual[i]))
            output << "filled-difference\t" << at.x << '\t' << at.y << '\t' << levels_[i] << '\t' << actual[i] << '\n';
    }
}
}
