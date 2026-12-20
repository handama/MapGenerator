#pragma once
#include "Paired.h"
#include "RampPlan.h"
#include <map>

namespace SymmetryStudy {
// Pick the conjugate contour from directed incidence. Local clearance
// can shorten an arm or change station numbers before the road arrives.
inline std::size_t Companion(const Action& act,std::span<const Contour> rims,std::size_t id) {
    std::map<RimEdge,std::size_t> owner;
    for (std::size_t j=0;j<rims.size();++j) if (rims[j].low==rims[id].low)
        for (auto e : rims[j].Edges()) owner.emplace(e,j);
    std::map<std::size_t,int> votes;
    for (auto e : rims[id].Edges()) if (auto it=owner.find(act.Map(e)); it!=owner.end()) ++votes[it->second];
    if (votes.empty()) throw std::runtime_error("no opposite directed cliff");
    return std::ranges::max_element(votes,{},[](const auto& a){ return a.second; })->first;
}

// Match the entire transverse opening to an ordinary native slope.
// Port order reverses under reflection, while high and low never swap.
inline std::optional<PlannedRamp> Counterpart(const Action& act,std::span<const Contour> rims,
    std::size_t id,const CliffRules& rules,const RampPlacement& r,std::vector<RimEdge> seam) {
    if (seam.empty()) throw std::runtime_error("request has no projected cut");
    for (auto& e : seam) e=act.Map(e);
    if (act.op!='R') std::ranges::reverse(seam);
    const auto& edges=rims[id].Edges();
    const auto centre=seam[seam.size()/2];
    const auto station=std::ranges::min_element(edges,{},[&](auto e) {
        const auto d=e.high-centre.high;
        return std::pair{d.x*d.x+d.y*d.y,e.outward!=centre.outward};
    });
    const auto [from,to]=ProjectInsertionEnds(rims[id],int(station-edges.begin()),seam);
    const auto cut=AnchorCurveInsertion(std::span(edges),from,to,rims[id].closed);
    if (!cut) return {};
    const auto [start,last]=*cut;
    const int out=seam.front().outward;
    const auto& slopes=rules.Ramps(out);
    const auto shape=std::ranges::find(slopes,r.shape->lanes,&RampShape::lanes);
    if (shape==slopes.end()) return {};
    const auto anchor=seam.front().high-shape->ports[0].cell;
    if (anchor+shape->ports[1].cell!=seam.back().high) return {};
    return PlannedRamp{{&*shape,anchor,r.datum,out,id,start,last},std::move(seam)};
}
} // namespace SymmetryStudy
