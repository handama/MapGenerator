#pragma once

#include "CurveConnections.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace NewGenerator
{
inline std::vector<RegionSpan> TransposeSpans(const std::vector<RegionSpan>& spans)
{
    std::vector<RegionSpan> result;
    for (const auto s : spans) for (int x=s.first; x<s.past; ++x) result.push_back({x,s.y,s.y+1});
    return UnionRegionSpans(std::move(result));
}

// Project actual fixed bodies and the unexpanded socket clearance
// separately. A new and a pre-existing vertex obey the same limits.
struct FixedSpaceProjection {
    using Spans=std::vector<RegionSpan>;
    Spans occupied,exclusive,solid,uneven;
    std::map<int,Spans> overhead,landings,faces,approaches,aprons;

    static Spans Rows(const std::set<Point>& cells) {
        Spans rows;
        for (auto p : cells) rows.push_back({p.y,p.x,p.x+1});
        return UnionRegionSpans(std::move(rows));
    }

    explicit FixedSpaceProjection(const FixedSpace& required) {
        auto local=required.body;
        for (auto p : required.overlays) local.erase(p);
        solid=Rows(local);
        uneven=Rows(required.uneven);
        local=required.Claims();
        local.insert(required.sockets.begin(),required.sockets.end());
        exclusive=Rows(local);
        for (auto [p,z] : required.landings.Cells()) {
            local.insert(p);
            landings[z].push_back({p.y,p.x,p.x+1});
        }
        for (auto& [z,rows] : landings) rows=UnionRegionSpans(std::move(rows));
        for (auto [p,z] : required.faces.Cells()) {
            local.insert(p);
            faces[z].push_back({p.y,p.x,p.x+1});
        }
        for (auto& [z,rows] : faces) rows=UnionRegionSpans(std::move(rows));
        for (auto [p,z] : required.approaches.Cells()) {
            local.insert(p);
            approaches[z].push_back({p.y,p.x,p.x+1});
        }
        for (auto [p,z] : required.room.aprons.Cells()) aprons[z].push_back({p.y,p.x,p.x+1});
        for (auto* layers : {&approaches,&aprons}) for (auto& [z,rows] : *layers)
            rows=UnionRegionSpans(std::move(rows));
        occupied=Rows(local);
        for (auto [p,z] : required.overhead.Cells()) overhead[z].push_back({p.y,p.x,p.x+1});
        for (auto& [z,rows] : overhead) rows=UnionRegionSpans(std::move(rows));
    }

    // In each pair of scan lines two intervals touch over one full
    // interval of translations. Bodies and socket room have different
    // counterparts, but the same geometry.
    static void Exclude(Spans& shifts,const std::set<Point>& part,const Spans& blocked) {
        for (auto a : Rows(part)) for (auto b : blocked)
            shifts.push_back({b.y-a.y,b.first-a.past+1,b.past-a.first});
    }

    Spans Offsets(const FixedSpace& space,bool freeMouths=false) const {
        Spans shifts;
        const auto exclude=[&](const std::set<Point>& part,const Spans& blocked) {
            Exclude(shifts,part,blocked);
        };
        exclude(space.body,occupied);
        exclude(space.clearance,occupied);
        if (freeMouths) {
            std::set<Point> mouths;
            for (const auto& [p,z] : space.approaches.Cells()) mouths.insert(p);
            exclude(mouths,occupied);
        }
        // Match FixedSpace::Conflict for a translated landing. A flat
        // contact can share an existing face or landing on its own plane.
        for (auto [p,z] : space.landings.Cells()) {
            const std::set<Point> cell{p};
            exclude(cell,exclusive);
            for (const auto* planes : {&faces,&landings})
                for (const auto& [height,rows] : *planes) if (z!=height) exclude(cell,rows);
            if (auto it=overhead.find(z); it!=overhead.end()) exclude(cell,it->second);
        }
        // An elevated footprint excludes only the part of the translated
        // structure reaching that plane. Its lower apron stays available.
        const auto& room=space.room;
        for (const auto& [level,rows] : landings) if (!room.aprons.empty()) {
            std::set<Point> apron;
            for (auto [p,z] : room.aprons.Cells()) if (SocketRoom::Conflicts(level,z)) apron.insert(p);
            exclude(apron,rows);
        }
        const auto separate=[&](const FixturePlanes& ends,const auto& held) {
            for (const auto& [level,rows] : held) {
                std::set<Point> same;
                for (auto [p,z] : ends.Cells()) if (z==level) same.insert(p);
                exclude(same,rows);
            }
        };
        if (!space.room.aprons.empty()) {
            std::set<Point> lips;
            for (auto [p,z] : space.room.aprons.Cells()) lips.insert(p);
            exclude(lips,solid);
        }
        if (!aprons.empty()) {
            auto frames=space.body;
            for (auto p : space.overlays) frames.erase(p);
            for (const auto& [z,rows] : aprons) exclude(frames,rows);
        }
        separate(space.room.aprons,approaches);
        separate(space.approaches,aprons);
        if (!space.overhead.empty() && !uneven.empty()) {
            std::set<Point> deck;
            for (auto [p,z] : space.overhead.Cells()) deck.insert(p);
            exclude(deck,uneven);
        }
        for (const auto& [level,rows] : overhead) {
            exclude(space.uneven,rows);
            std::set<Point> upper;
            for (auto [p,z] : space.faces.Cells()) if (z>=level) upper.insert(p);
            for (auto [p,z] : room.upper.Cells()) if (z>=level) upper.insert(p);
            exclude(upper,rows);
        }
        return UnionRegionSpans(std::move(shifts));
    }

    // Translation obstacles for a clear exit from each flat arm. A
    // shoulder can sometimes share a contact, so hard Fits/Offsets
    // continue to describe only the declared fixture requirements.
    Spans ClearOffsets(const FixedSpace& space,bool freeMouths) const {
        auto shifts=Offsets(space,freeMouths);
        if (space.room.flatArms.empty() || solid.empty()) return shifts;
        Exclude(shifts,space.room.ApronEnvelope(),solid);
        return UnionRegionSpans(std::move(shifts));
    }

    // An outside turn spans both contact faces plus the flat apron.
    // Only real surface bodies compete for this optional room.
    static constexpr int TurnReach=2+FlatApronReach;
    // A moving stop and a moving bank see the same turn at the same
    // distance. An occupied overlay can share the shore. Its dry
    // landing and any actual surface frames still need room.
    static bool CrowdsTurn(const MapDomain& map,Point p,const auto& occupied) {
        bool hit=false;
        VisitClearanceVicinity(map,p,[&](Point q){if (!hit && occupied(q)) hit=true;},TurnReach);
        return hit;
    }
    static bool CrowdsTurn(const MapDomain& map,const SocketRoom& room,const FixedSpace& fixed) {
        if (fixed.body.empty() && fixed.landings.empty()) return false;
        return std::ranges::any_of(room.flatArms,[&](Point p){
            return CrowdsTurn(map,p,[&](Point q){return fixed.SurfaceBody(q) || fixed.landings.contains(q);});
        });
    }
    Spans TurnOffsets(const MapDomain& map,const FixedSpace& space) const {
        if (space.room.flatArms.empty() || solid.empty()) return {};
        std::set<Point> turns;
        for (auto p:space.room.flatArms)
            VisitClearanceVicinity(map,p,[&](Point q){turns.insert(q);},TurnReach);
        Spans offsets;
        Exclude(offsets,turns,solid);
        return UnionRegionSpans(std::move(offsets));
    }

    static int Boundary(const Spans& blocked,Point axis,int sign,int first=0) {
        int n=sign*first;
        while (Covers(blocked,{n*axis.x,n*axis.y})) n+=sign;
        return n;
    }
};

struct FixedOffsets {
    const std::vector<RegionSpan>& rows;
    const FixedSpace& space;
    std::vector<RegionSpan> columns{};

    // Along either axis the diamond has the same inclusive cross
    // section. Intersect the socket windows before projecting obstacles.
    // A clear origin outside one window is not a usable boundary.
    int SocketInset(MapBounds bounds,Point travel) const {
        int first=0;
        for (const auto* cells : {&space.sockets,&space.socketPeers}) for (auto p : *cells) {
            const auto [lo,hi]=bounds.AxisRange(travel.x ? p.y : p.x);
            const int at=travel.x ? p.x : p.y;
            first=std::max(first,travel.x+travel.y>0 ? lo-at : at-hi);
        }
        return first;
    }

    template<class Allows>
    std::optional<Point> Project(Point axis,int sign,bool fixedWall,const Allows& allows,
        std::optional<MapBounds> bounds={}) {
        // Project to a side of the connected forbidden interval.
        // A fixed wall has only one transverse station. Otherwise
        // the nearest point can be a corner between two obstacles.
        std::optional<Point> best;
        std::array<int,3> distance{std::numeric_limits<int>::max(),0,0};
        const auto admit=[&](Point d) {
            const auto x=std::abs(d.x),y=std::abs(d.y);
            // A guide-only change counts displaced edges. A translated
            // frame moves rigidly on the two axes together.
            const std::array key{space.body.empty() ? x+y : x*x+y*y,x+y,std::abs(axis.x*d.y-axis.y*d.x)};
            if (key>=distance) return;
            if (!allows(d)) return;
            distance=key;
            best=d;
        };
        const int first=bounds ? SocketInset(*bounds,{axis.x*sign,axis.y*sign}) : 0;
        const int offset=FixedSpaceProjection::Boundary(rows,axis,sign,first);
        const Point shift{axis.x*offset,axis.y*offset};
        admit(shift);
        // An approach can overlap itself during translation. Keep
        // an incident arm axial while the old or new body is still
        // inside the other's reservation.
        const auto overlaps=[&](Point d) {
            const auto& part=space.body.empty() ? space.clearance : space.body;
            return std::ranges::any_of(part,[&](Point p){return space.Blocks(p+d) || space.Blocks(p-d);});
        };
        const auto axial=best;
        // With a retained arm only one axis is available. A
        // transverse shift at its free end keeps the other end fixed.
        if (!axial || !overlaps(shift)) {
            const auto cross=axis.x ? Point{0,1} : Point{1,0};
            const auto from=FixedSpaceProjection::Boundary(rows,cross,-1),to=FixedSpaceProjection::Boundary(rows,cross,1);
            if (!axis.x && columns.empty()) columns=TransposeSpans(rows);
            for (auto s : (axis.x ? rows : columns)) {
                if (s.first>0 || s.past<=0 || s.y<=from || s.y>=to) continue;
                const int u=(axis.x+axis.y)*sign>0 ? s.past : s.first-1;
                const auto d=axis.x ? Point{u,s.y} : Point{s.y,u};
                if (fixedWall || (std::abs(u)>=std::abs(s.y) && (!axial || !overlaps(d)))) admit(d);
            }
        }
        return best;
    }

    // Rigid motion is a single projection of the complete shape.
    // All four directions use the same forbidden translations.
    template<class Allows>
    std::optional<Point> Nearest(const Allows& clear) {
        std::optional<Point> shift;
        const auto cost=[](Point d){return d.x*d.x+d.y*d.y;};
        for (auto axis : Direction) if (auto d=Project(axis,1,false,clear))
            if (!shift || cost(*d)<cost(*shift)) shift=d;
        return shift;
    }
};
}
