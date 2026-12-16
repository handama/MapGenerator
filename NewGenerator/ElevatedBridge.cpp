#include "ElevatedBridge.h"
#include "GroundBridge.h"
#include "RampPlan.h"
#include "JunctionPlan.h"
#include "TerrainRules/BoundaryWindows.h"

#include <algorithm>
#include <stdexcept>

namespace NewGenerator
{
void SupportSite::IncludeApproach(std::span<const Point> footprint)
{
    approachRims=CombineRegionRims(approachRims,OutlineCellRegion(footprint,true),RimOperation::Join);
}

void SupportSite::FixHead(Point center,Point outward)
{
    const auto direction=std::ranges::find(Direction,outward);
    if (direction==Direction.end()) throw std::runtime_error("unaligned abutment");
    heads.push_back({center,int(direction-Direction.begin())});
    std::vector<Point> wall,deck;
    for (auto edge : BridgeSpan::HeadWall(heads.back())) wall.push_back(edge.high);
    IncludeApproach(wall);
    VisitCrossSection(center+outward,outward,2*MapGenWoodBridges::RoadHalfWidth+1,
        [&](Point p){deck.push_back(p);});
    overhang=CombineRegionRims(overhang,OutlineCellRegion(deck,true),RimOperation::Join);
}

// The same two sockets, landing and native frames constrain every
// proposed bank, including a terminal support on the opposite side.
std::optional<FixedSpace> SupportBanks::HeadSpace(const CliffRules& rules,Point at,Point outward,
    int datum,const PathProfile& profile) const
{
    const auto dir=std::ranges::find(Direction,outward);
    if (dir==Direction.end()) return {};
    const RimEdge face{at,int(dir-Direction.begin())};
    const bool paved=profile.family==BoundaryFamily::Highway;
    const auto onWater=[&](Point p){ return map.Contains(p) && !wet.empty() && wet[map.Index(p)]!=0; };
    const auto head=BridgeSpan::HeadAt(rules,face,datum,paved,onWater(face.Low()));
    if (!head) return {};
    FixedSpace space;
    BridgeSpan::ReserveHead(space,face,*head);
    const auto surface=[&](Point p){return ReadBoundaryCell(map,wet,p);};
    int contacts=0,previous=0;
    for (int distance=1; distance<=BridgeSpan::MaximumHighLength; ++distance) {
        at=at+outward;
        if (!map.Contains(at)) break;
        const auto here=surface(at);
        if (here.level>datum) {
            const RimEdge opposite{at,face.outward^2};
            if (distance<BridgeSpan::RequiredSpan(rules,face,opposite,datum,paved,surface,contacts)) return {};
            break;
        }
        if (distance>1 && previous!=here.waterOwner)
            contacts+=ProfileFor(BoundaryFamily::Shore).ContactWidth();
        previous=here.waterOwner;
    }
    if (!HasConstraints()) return space;
    // A mixed contact may need the dry return when its short bank
    // cannot carry both transitions. Survey the real lower frames and
    // socket arms before fixing the wall, even if its centre is wet.
    const auto needsReturn=[&](Point p) {
        return map.Contains(p) && !onWater(p) && map.Level(p)==datum;
    };
    if (head->onWater && std::ranges::none_of(space.body,needsReturn) &&
        std::ranges::none_of(space.approaches.Cells(),[&](const auto& arm){return needsReturn(arm.first);})) return space;
    const auto dry=BridgeSpan::HeadAt(rules,face,datum,paved,false);
    if (!dry || !ClearsRetainedBanks(map,water,wet,rules,*dry,retained,&space)) return {};
    return space;
}

// The guide and the proposed plateau determine one directed face per
// approach. Freeze it once, before contact, union, cuts or curve editing.
bool SupportSite::LocateHeads(const SupportBanks& banks,std::vector<RegionSpan>& plateau,
    const CliffRules& rules,int datum,const PathProfile& profile,const FixedSpace& transverse)
{
    const auto& map=banks.map;
    const auto surface=[&](Point p){ return ReadBoundaryCell(map,banks.wet,p); };
    const auto fixed=heads.empty() ? 0 : heads.size()-approaches.size();
    FixedSpace placed;
    if (heads.empty()) for (const auto& [road,step,approach,owner] : approaches) {
        if (owner) throw std::logic_error("a classified bridge lost its fixed wall");
        auto wall=road;
        // The chosen curve owns the wall on either side of a bank.
        // Leave the other abutment its full native span.
        const auto room=[&](Point at) {
            const auto space=banks.HeadSpace(rules,at,step,datum,approach);
            return space && transverse.Fits(*space) && transverse.AllowsApproaches(*space) && !TransitionConflict(banks.water,*space);
        };
        std::vector<Point> extension;
        const auto advance=[&]() {
            wall=wall+step;
            VisitCrossSection(wall,step,approach.lanes,[&](Point p) { extension.push_back(p); });
        };
        while (Covers(plateau,wall+step) && room(wall+step)) advance();
        if (approaches.size()>1) {
            // Arms on one bank share its landing. Their physical heads
            // and outgoing sockets must remain free of each other.
            const auto side=int(std::ranges::find(Direction,step)-Direction.begin());
            for (;;) {
                const RimEdge face{wall,side};
                if (!map.Contains(face.Low())) return false;
                const auto head=BridgeSpan::HeadAt(rules,face,datum,
                    approach.family==BoundaryFamily::Highway,surface(face.Low()).waterOwner!=0);
                if (!head) break; // Report missing art at span proposal.
                FixedSpace arm;
                BridgeSpan::ReserveHead(arm,face,*head);
                if (placed.AllowsApproaches(arm) &&
                    std::ranges::none_of(arm.body,[&](Point p){return placed.Blocks(p);})) {
                    placed.Add(arm);
                    break;
                }
                if (!map.Contains(face.Low()+step) || !room(face.Low())) return false;
                advance();
            }
        }
        IncludeApproach(extension);
        FixHead(wall,step);
    }
    // A head may stop before the end of an irregular plateau. Its
    // own optional growth cannot rise again beneath the first span.
    std::vector<Point> deck;
    for (std::size_t i=fixed; i<heads.size(); ++i) {
        const auto step=Direction[heads[i].outward];
        auto row=heads[i].high;
        for (int j=1; j<BridgeSpan::MinimumHighLength; ++j) {
            row=row+step;
            VisitCrossSection(row,step,2*MapGenWoodBridges::RoadHalfWidth+1,[&](Point p) {
                if (map.Contains(p)) deck.push_back(p);
            });
        }
    }
    for (std::size_t i=0; i<heads.size(); ++i) {
        const auto& head=heads[i];
        const bool paved=(i<fixed ? profile : approaches[i-fixed].profile).family==BoundaryFamily::Highway;
        const auto bound=i<fixed ? std::optional<int>{} : approaches[i-fixed].owner;
        const int owner=bound ? *bound : surface(head.Low()).waterOwner;
        const auto piece=BridgeSpan::HeadAt(rules,head,datum,paved,owner!=0);
        if (!piece) continue; // Missing art is diagnosed by the physical span proposal.
        // Landing rows belong to the upper owner even when the path
        // narrows immediately beyond the socket. Include them before
        // a union can enclose a pocket underneath the fixed approach.
        FixedSpace space;
        BridgeSpan::ReserveHead(space,head,*piece);
        // Split the actual body on its through seam. An overhang can
        // cross the wall without lifting the region below the span.
        const std::vector<Point> body(space.body.begin(),space.body.end());
        auto split=SplitEnvelope(map,OutlineCellRegion(body,true),head);
        AppendRims(approachRims,std::move(split.right));
        AppendRims(overhang,std::move(split.left));
        for (const auto& row : space.landings.Parts())
            AppendRims(approachRims,ExpandRegionRims(map,OutlineCellRegion(row.footprint,true),1,false));
    }
    approachRims=CombineRegionRims(approachRims,{},RimOperation::Join);
    overhang=CombineRegionRims(overhang,OutlineCellRegion(deck,true),RimOperation::Join);
    auto outline=CombineRegionRims(OutlineRegionSpans(plateau,true),overhang,RimOperation::Subtract);
    outline=CombineRegionRims(outline,approachRims,RimOperation::Join);
    plateau=RegionInterior(outline,map.Extent());
    if (!overhang.empty() && !approachRims.empty()) {
        plateau=AttachedHigh(map,plateau,RegionInterior(approachRims,map.Extent()));
        if (plateau.empty()) return false;
    }
    return true;
}

FixedSpace ReturnGradeSpace(const CliffRules& rules,Point upper,int direction,int datum,const PathProfile& profile)
{
    const auto& shape=rules.PathRamp(profile.family,direction);
    return RampPlacement{&shape,upper-shape.upperLanding,datum,direction}.Space();
}
}
