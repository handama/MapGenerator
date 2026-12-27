#include "PassageOrder.h"
#include "GroundBridge.h"

#include <algorithm>
#include <map>
#include <numeric>
#include <stdexcept>

namespace NewGenerator
{
namespace
{
bool AppendRamps(const MapSymmetry& action,std::span<const int> fronts,
    std::span<const PlannedRamp> ramps,std::vector<PassagePort>& ports)
{
    ports.reserve(ramps.size());
    for (std::size_t first=0;first<ramps.size();) {
        const auto id=ramps[first].contour;
        const auto face=fronts[id];
        if (face>=0 && action.fronts[face].terminalOf>=0 &&
            std::ranges::any_of(ports,[&](const auto& p) { return p.contour==id; })) return false;
        const auto period=std::size_t(action.AccessOrder(face));
        if (!period || action.order%period || first+period>ramps.size()) return false;
        for (std::size_t k=0;k<period;++k) {
            const auto& r=ramps[first+k];
            ports.push_back({r.contour,r.first,first+(k+1)%period});
        }
        first+=period;
    }
    return true;
}

bool AppendApproaches(const MapSymmetry& action,std::span<const Contour> rims,std::vector<PassagePort>& ports)
{
    const auto base=ports.size();
    for (const auto& contact:action.approaches) {
        if (contact.contour>=rims.size()) return false;
        const auto& edges=rims[contact.contour].Edges();
        const auto found=std::ranges::find(edges,RimEdge{contact.high,contact.outward});
        if (found==edges.end()) return false;
        ports.push_back({contact.contour,int(found-edges.begin()),base+contact.next});
    }
    return true;
}

// A closed rim may choose its seam anywhere. An open rim may not.
// Reflection exchanges predecessor and successor on both banks.
bool Ordered(const MapSymmetry& action,std::span<const Contour> curves,std::span<const PassagePort> ports)
{
    const auto count=ports.size();
    std::vector<std::size_t> order(count);
    std::iota(order.begin(),order.end(),0);
    std::ranges::sort(order,{},[&](auto i){return std::pair{ports[i].contour,ports[i].first};});
    const auto image=[&](std::size_t i)->const PassagePort& {return ports[ports[order[i]].next];};
    for (std::size_t begin=0;begin<count;) {
        auto end=begin+1;
        const auto id=ports[order[begin]].contour;
        const bool reflect=action.Reverses(curves[id].waterRegion);
        while (end<count && ports[order[end]].contour==id) ++end;
        int wraps=0;
        for (auto i=begin;i<end;++i) {
            const auto& a=image(i);
            if (a.contour!=image(begin).contour) return false;
            if (i+1==end && (!curves[id].closed || end==begin+1)) break;
            const auto& b=image(i+1==end ? begin : i+1);
            if (a.first==b.first) return false;
            if (reflect ? a.first<b.first : a.first>b.first) ++wraps;
        }
        if (wraps>int(curves[id].closed)) return false;
        begin=end;
    }
    return true;
}
}

OrderPrediction PassageOrder::CheckPortsOrder(bool reflect,std::span<const Contour> curves,
    std::span<const PassagePort> ports)
{
    const auto count=ports.size();
    if (!count) return {};
    std::vector<std::size_t> order(count);
    std::iota(order.begin(),order.end(),0);
    std::ranges::sort(order,{},[&](auto i){return std::pair{ports[i].contour,ports[i].first};});
    const auto image=[&](std::size_t i)->const PassagePort& {return ports[ports[order[i]].next];};
    for (std::size_t begin=0;begin<count;) {
        auto end=begin+1;
        const auto id=ports[order[begin]].contour;
        if (id>=curves.size()) return {};
        while (end<count && ports[order[end]].contour==id) ++end;
        int wraps=0;
        for (auto i=begin;i<end;++i) {
            if (ports[order[i]].next>=count || ports[order[begin]].next>=count) return {};
            const auto& a=image(i);
            if (a.contour!=image(begin).contour)
                return {OrderFeasibility::Impossible,OrderConflict::ImageContourMismatch};
            if (i+1==end && (!curves[id].closed || end==begin+1)) break;
            const auto& b=image(i+1==end ? begin : i+1);
            if (a.first==b.first) return {}; // subset monotonicity does not cover equality
            if (reflect ? a.first<b.first : a.first>b.first) ++wraps;
        }
        if (wraps>int(curves[id].closed)) {
            const OrderConflict why=curves[id].closed ? OrderConflict::ExcessWraps : OrderConflict::OpenOrderInversion;
            return {OrderFeasibility::Impossible,why};
        }
        begin=end;
    }
    return {};
}

OrderPrediction PassageOrder::PredictRamps(const MapSymmetry& action,std::span<const Contour> curves,
    std::span<const int> fronts,std::span<const PlannedRamp> ramps)
{
    if (!action.Enabled() || ramps.empty()) return {};
    std::vector<PassagePort> ports;
    if (!AppendRamps(action,fronts,ramps,ports)) return {};
    if (!AppendApproaches(action,curves,ports)) return {};
    return CheckPortsOrder(action.Reflection(),curves,ports);
}

bool PassageOrder::Contacts(const MapSymmetry& action,std::span<const Contour> rims,
    std::span<const PassagePort> ports)
{
    return Ordered(action,rims,ports);
}

bool PassageOrder::Ramps(const MapSymmetry& action,std::span<const Contour> curves,
    std::span<const int> fronts,std::span<const PlannedRamp> ramps)
{
    if (!action.Enabled() || ramps.empty()) return true;
    std::vector<PassagePort> ports;
    return AppendRamps(action,fronts,ramps,ports) && AppendApproaches(action,curves,ports) &&
        Ordered(action,curves,ports);
}

void PassageOrder::BindApproaches(MapSymmetry& action,std::span<const Contour> rims,
    const PathBridges& bridges)
{
    action.approaches.clear();
    if (!action.Enabled() || bridges.heads.empty()) return;
    // A bridge over a valley already has two fixed cliff seats when
    // walking ramps are chosen. Preserve the order of both types of
    // entrance together. A shore-only head is outside the relief graph.
    std::map<std::size_t,std::vector<Deck>> groups;
    std::set<std::size_t> mixed;
    for (const auto& bridge:bridges.spans) {
        if (!bridge.symmetryGroup || !bridge.span.elevated || !bridge.firstHead || bridge.banks.size()!=2) continue;
        Deck ends{};
        for (int side:{0,1}) {
            const auto& arc=bridges.heads.at(*bridge.firstHead+side).arc.connection;
            if (arc.contour>=rims.size()) { mixed.insert(bridge.symmetryGroup); break; }
            const int n=int(rims[arc.contour].Edges().size());
            ends[side]={arc.contour,((arc.cut.first+arc.cut.last)/2)%n,0};
        }
        groups[bridge.symmetryGroup].push_back(ends);
    }
    if (groups.empty()) return;
    PassageOrder order(action,rims,{});
    for (const auto& [id,group]:groups)
        if (!mixed.contains(id) && !order.Insert(group))
            throw std::logic_error("bridge heads have incompatible approach order");
    for (const auto& p:order.ports_) {
        const auto& e=rims[p.contour].Edges().at(p.first);
        action.approaches.push_back({p.contour,e.high,e.outward,p.next});
    }
}

PassageOrder::PassageOrder(const MapSymmetry& action,std::span<const Contour> rims,
    std::span<const PlannedRamp> ramps,Domain domain)
    : action_(action),rims_(rims)
{
    if (!action.Enabled()) return;
    peers_=action.RimPeers(rims);
    // A dead end can have its own stair, never a through crossing.
    const auto fronts=action.Fronts(rims);
    for (std::size_t i=0;i<fronts.size();++i)
        if (fronts[i]>=0 && action.fronts[fronts[i]].terminalOf>=0) peers_[i]=rims.size();
    if (!AppendRamps(action,fronts,ramps,ports_) ||
        (domain==Domain::WithRelief && !AppendApproaches(action,rims,ports_)) ||
        !Ordered(action,rims,ports_))
        throw std::logic_error("unbound approach order before bridge planning");
}

// A ground deck and a shallow passage split the same directed bank.
// At different planning stages the shore list can be standalone or
// appended to the relief contours. Recover each actual dry-to-wet edge
// after any edits, independently of the old contour and station numbers.
void PassageOrder::BindGroundCrossings(const PathBridges& prior)
{
    if (!action_.Enabled()) return;
    std::map<std::size_t,std::vector<Deck>> groups;
    for (const auto& bridge:prior.spans) {
        if (!bridge.symmetryGroup || bridge.span.exitSide>=0 || bridge.span.elevated || bridge.banks.size()<2) continue;
        const auto& a=bridge.banks.front();
        const auto& b=bridge.banks.back();
        if (a.fromOwner || !a.toOwner || !b.fromOwner || b.toOwner) continue;
        Deck mouths{};
        for (int side:{0,1}) {
            const auto& hit=side ? b : a;
            const auto wet=side ? hit.from : hit.to;
            const auto dry=side ? hit.to : hit.from;
            const auto owner=std::size_t(side ? hit.fromOwner : hit.toOwner);
            bool found=false;
            for (std::size_t i=0;i<rims_.size();++i) {
                if (rims_[i].waterRegion!=owner) continue;
                const auto& edges=rims_[i].Edges();
                const auto e=std::ranges::find_if(edges,[&](RimEdge x) {
                    return x.high==dry && x.Low()==wet;
                });
                if (e==edges.end()) continue;
                mouths[side]={i,int(e-edges.begin()),0};
                found=true;
                break;
            }
            if (!found) throw std::logic_error("unbound ground bridge on edited bank");
        }
        groups[bridge.symmetryGroup].push_back(mouths);
    }
    for (const auto& [key,decks]:groups)
        if (!Insert(decks)) throw std::logic_error("inconsistent ground bridge order on shores");
}

bool PassageOrder::Matches(const PassagePort& from,const PassagePort& to,int turns) const
{
    auto owner=from.contour;
    for (int i=0;i<turns && owner<peers_.size();++i) owner=peers_[owner];
    if (owner!=to.contour || owner>=rims_.size()) return false;
    return MatchesInterval(from,to,turns);
}

bool PassageOrder::MatchesInterval(const PassagePort& from,const PassagePort& to,int turns) const
{
    // Identify a gap by the preceding occupied station. After a mirror
    // the same gap is named by its following station. This also handles
    // the unbounded intervals before and after a river mouth.
    const auto neighbour=[&](const PassagePort& p,bool reverse) {
        auto closest=ports_.size();
        int best=int(rims_[p.contour].Edges().size())+1;
        for (std::size_t i=0;i<ports_.size();++i) {
            const auto& other=ports_[i];
            if (other.contour!=p.contour) continue;
            int distance=reverse ? other.first-p.first : p.first-other.first;
            if (distance<0 && rims_[p.contour].closed) distance+=int(rims_[p.contour].Edges().size());
            if (distance>=0 && distance<best) { best=distance; closest=i; }
        }
        return closest;
    };
    auto prior=neighbour(from,false);
    for (int i=0;i<turns && prior<ports_.size();++i) prior=ports_[prior].next;
    return prior==neighbour(to,action_.Reverses(rims_[from.contour].waterRegion) && turns%2);
}

// Solve the two ends together. Once an endpoint has an image, its
// mate and both neighbours are forced. Only disconnected sets with
// no previous contacts can have more than one initial correspondence.
bool PassageOrder::Insert(std::span<const Deck> group)
{
    if (!action_.Enabled() || group.empty()) return true;
    if (action_.order%group.size()) return false;
    auto ports=ports_;
    const auto fixed=ports.size(),count=fixed+2*group.size();
    for (const auto& deck : group) for (auto p : deck) {
        if (p.contour>=rims_.size() || peers_[p.contour]>=rims_.size()) return false;
        p.next=count;
        ports.push_back(p);
    }
    std::vector<std::size_t> order(count),before(count,count),after(count,count);
    std::iota(order.begin(),order.end(),0);
    std::ranges::sort(order,{},[&](auto i){return std::pair{ports[i].contour,ports[i].first};});
    for (std::size_t start=0;start<count;) {
        const auto rim=ports[order[start]].contour;
        auto end=start+1;
        while (end<count && ports[order[end]].contour==rim) ++end;
        for (auto i=start;i<end;++i) {
            if (i+1==end && !rims_[rim].closed) break;
            const auto a=order[i],b=order[i+1==end ? start : i+1];
            if (a!=b && ports[a].first==ports[b].first) return false;
            after[a]=b;
            before[b]=a;
        }
        start=end;
    }
    const auto mate=[&](auto i){return fixed+((i-fixed)^1u);};
    std::vector<std::size_t> assigned;
    std::vector<bool> used(count);
    const auto bind=[&](auto&& self,std::size_t i,std::size_t j)->bool {
        if (i==count || j==count) return i==j;
        if (ports[i].next!=count) return ports[i].next==j;
        if (j<fixed || used[j] || peers_[ports[i].contour]!=ports[j].contour) return false;
        assigned.push_back(i);
        ports[i].next=j;
        used[j]=true;
        const auto reverse=action_.Reverses(rims_[ports[i].contour].waterRegion);
        return self(self,mate(i),mate(j)) && self(self,before[i],reverse ? after[j] : before[j])
            && self(self,after[i],reverse ? before[j] : after[j]);
    };
    const auto solve=[&](auto&& self)->bool {
        auto i=fixed;
        while (i<count && ports[i].next!=count) ++i;
        if (i==count) {
            // One deck can exchange its own ends. Distinct decks in
            // the same proposal must still form a single orbit.
            auto at=fixed;
            std::size_t period=0;
            for (int k=1;k<=action_.order;++k) {
                at=ports[at].next;
                if (!period && (at==fixed || at==mate(fixed))) period=k;
            }
            return at==fixed && period==group.size();
        }
        // An unanchored closed rim admits both cyclic directions.
        // Even a pair of decks can have two images when both ends of
        // each deck sit on one rim. Bind the physical image first so
        // subsequent contacts see the corresponding interval.
        std::vector<std::size_t> images(count-fixed);
        std::iota(images.begin(),images.end(),fixed);
        if (group.size()>1) {
            const auto seat=[&](std::size_t at) {
                const auto& port=ports[at];
                return rims_[port.contour].Edges().at(port.first).high;
            };
            const auto water=rims_[ports[i].contour].waterRegion;
            const auto step=water && action_.riverOrder ? action_.order/action_.riverOrder : 1;
            const auto target=action_.RimImage(seat(i),water,step);
            std::ranges::stable_sort(images,{},[&](std::size_t j) {
                const auto d=seat(j)-target;
                return d.x*d.x+d.y*d.y;
            });
        }
        const auto checkpoint=assigned.size();
        for (const auto j:images) {
            if (bind(bind,i,j) && self(self)) return true;
            while (assigned.size()>checkpoint) {
                auto& arc=ports[assigned.back()];
                used[arc.next]=false;
                arc.next=count;
                assigned.pop_back();
            }
        }
        return false;
    };
    if (!solve(solve)) return false;
    ports_=std::move(ports);
    return true;
}
}
