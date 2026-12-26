#pragma once

#include "CliffRules.h"

#include <algorithm>
#include <cstdlib>
#include <map>
#include <optional>
#include <span>

namespace NewGenerator
{
// A query result refers to one incident side of the current outline.
// Editing a rim produces a new result. A sample cannot be retargeted.
struct BoundarySurfaceCell {
    const int level, waterOwner;
    bool operator==(const BoundarySurfaceCell&) const = default;
};

struct BoundaryFillCell {
    int level, waterOwner, tile;
};

using BoundaryFill = std::array<BoundaryFillCell,2>;

struct CurveWaveSample {
    Point at;
    double multiplier;
};

struct CurveWave {
    int strength;
    double multiplier=1.;
    int sampleReach=0;
    std::vector<CurveWaveSample> samples;
    double areaBalance=0.;
    int targetAreaDelta=0;
    // Optional edits spend signed area, not lateral distance. If earlier
    // constraints put the guide outside its allowance, accept improvements.
    std::optional<int> areaAllowance;
    bool AllowsArea(int current2,int change2) const {
        return !areaAllowance || std::abs(current2+change2)<=std::max(2*(*areaAllowance),std::abs(current2));
    }

    double MultiplierAt(Point at) const;
    int RunWidth(Point at,std::uint32_t variation) const;
    double At(Point at) const { return strength ? strength*MultiplierAt(at) : 0.; }
};

struct CurveShapingRules {
    int cornerRoom, minimumShoulder, minimumOffset, maximumOffset;
    bool fitShortRuns;

    int StyleOffset(double wave) const;
};

// A flat apron checks the touching row, including diagonal contacts.
// Planning uses the same neighbourhood for clearance preferences.
inline constexpr int FlatApronReach=1;

struct BoundaryProfile {
    // Edit layers follow the directed rim. Adjacent layers differ by one.
    static constexpr int LeftLayer=0, RightLayer=1;
    BoundaryFamily family;
    CurveShapingRules curve;
    bool needsBothFaces, allowsRepeatedArt;
    int connectedLayer, heightStep;
    bool matchFrameMaterial;
    bool keepsExposedFootClear, needsFlatApron;
    std::array<bool,2> fillWater;

    int ContactWidth() const { return 1+needsBothFaces+needsFlatApron; }
    bool CheckDryGapWith(const BoundaryProfile& peer) const {
        return needsFlatApron!=peer.needsFlatApron;
    }
    bool NeedsFreeApron(const CliffShape& shape,const CliffFrame& frame) const {
        return needsFlatApron && !WetShoreFrame(frame) && shape.beach.minimum.empty();
    }
    bool CoversEdge(bool right,bool left) const { return needsBothFaces ? right && left : right || left; }
    int EditLayer(const Contour& contour,int level,int waterOwner) const;
    int SurfaceLayer(const Contour& contour,BoundarySurfaceCell cell) const;
    int AdjacentSide(const Contour& contour,BoundarySurfaceCell cell) const;
    int FrameSide(const CliffFrame& frame) const;
    std::optional<int> ContactSide(const CliffShape& shape,const CliffFrame& frame,Point origin,Point near,int direction) const;
    BoundarySurfaceCell SurfaceForSide(const Contour& contour,int side) const;
    BoundaryFill MakeFill(const Contour& contour,int waterTile) const;
};

// A transverse segment must still meet the specified side of the
// region. The point of intersection can move anywhere on it.
struct CurveCrossing {
    std::size_t owner;
    int side;
    Point first,last;
    CurveCrossing(std::size_t id,int layer,Point a,Point b)
        : owner(id),side(layer),first(std::min(a,b)),last(std::max(a,b)) {}

    bool Includes(Point p) const {
        return p.x>=first.x && p.x<=last.x && p.y>=first.y && p.y<=last.y;
    }
    Point Contact(const RimEdge& e) const {
        return side==BoundaryProfile::LeftLayer ? e.Low() : e.high;
    }
    bool Touches(const RimEdge& e) const { return Includes(Contact(e)); }
};

struct CurveCrossings {
    std::span<const CurveCrossing> lines{};
    std::span<const Contour> rims{};
    // A change can only lose an incident curve if its swept region
    // includes a former contact on the departing side.
    template<class Sweep,class Lost>
    bool KeepsCrossings(const Contour& active,const Sweep& sweep,Lost lost,
        std::span<const RimEdge> incoming,std::span<const RimEdge> retained) const {
        if (sweep.empty()) return true;
        for (const auto& line : lines) {
            if (line.owner!=active.waterRegion) continue;
            if (std::none_of(sweep.lower_bound(line.first),sweep.upper_bound(line.last),
                [&](const auto& item){ return lost(line,item); })) continue;
            if (std::ranges::any_of(incoming,[&](const auto& e){return line.Touches(e);})) continue;
            // A neighbouring arc can share the same contact. It cannot
            // supply a second crossing at a point this edit just removed.
            const auto stays=[&](const RimEdge& edge) {
                const auto p=line.Contact(edge);
                if (!line.Includes(p)) return false;
                const auto it=sweep.find(p);
                return it==sweep.end() || !lost(line,*it);
            };
            if (!std::ranges::any_of(retained,stays) &&
                !std::ranges::any_of(rims,[&](const Contour& other) {
                    return &other!=&active && other.waterRegion==line.owner &&
                        std::ranges::any_of(other.Edges(),stays);
                })) return false;
        }
        return true;
    }
    bool Retained(const Contour& active,const std::map<Point,int>& sweep,
        std::span<const RimEdge> incoming,std::span<const RimEdge> retained={}) const {
        return KeepsCrossings(active,sweep,[](const auto& line,const auto& delta) {
            return delta.second!=line.side && line.Includes(delta.first);
        },incoming,retained);
    }
};

const BoundaryProfile& ProfileFor(BoundaryFamily family);
const BoundaryProfile& ProfileFor(const Contour& contour);
}
