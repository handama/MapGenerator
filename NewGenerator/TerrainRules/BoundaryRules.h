#pragma once

#include "CliffRules.h"

namespace NewGenerator
{
struct BoundarySurfaceCell {
    int level, waterOwner;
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

    double MultiplierAt(Point at) const;
    double At(Point at) const { return strength ? strength*MultiplierAt(at) : 0.; }
};

struct CurveShapingRules {
    int cornerRoom, minimumShoulder, minimumOffset, maximumOffset;
    bool fitShortRuns;

    int StyleOffset(double wave) const;
};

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

    bool CoversEdge(bool right,bool left) const { return needsBothFaces ? right && left : right || left; }
    int EditLayer(const Contour& contour,int level,int waterOwner) const;
    int SurfaceLayer(const Contour& contour,BoundarySurfaceCell cell) const;
    int AdjacentSide(const Contour& contour,BoundarySurfaceCell cell) const;
    int FrameSide(const CliffFrame& frame) const;
    std::optional<int> ContactSide(const CliffShape& shape,const CliffFrame& frame,Point origin,Point near,int direction) const;
    BoundarySurfaceCell SurfaceForSide(const Contour& contour,int side) const;
    BoundaryFill MakeFill(const Contour& contour,int waterTile) const;
};

const BoundaryProfile& ProfileFor(const Contour& contour);
}
