#include "BoundaryRules.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace NewGenerator
{
bool CurveCrossings::Rejoined(const Contour& active,const CurveCrossing& line,
    std::span<const RimEdge> incoming,std::span<const RimEdge> retained) const
{
    const auto touches=[&](const RimEdge& e) { return line.Touches(e); };
    return std::ranges::any_of(incoming,touches) || std::ranges::any_of(retained,touches) ||
        std::ranges::any_of(rims,[&](const Contour& other) {
            return &other!=&active && other.waterRegion==line.owner && std::ranges::any_of(other.Edges(),touches);
        });
}

double CurveWave::MultiplierAt(Point at) const
{
    int nearest=sampleReach ? sampleReach*sampleReach+1 : std::numeric_limits<int>::max();
    double scale=multiplier;
    for (const auto& sample : samples) {
        const auto delta=sample.at-at;
        const int distance=delta.x*delta.x+delta.y*delta.y;
        if (distance<nearest) {
            nearest=distance;
            scale=sample.multiplier;
        }
    }
    return scale;
}

int CurveShapingRules::StyleOffset(double wave) const
{
    return static_cast<int>(std::lround(std::lerp(static_cast<double>(minimumOffset),static_cast<double>(maximumOffset),wave/100.)));
}

int BoundaryProfile::EditLayer(const Contour& contour,int level,int waterOwner) const
{
    if (heightStep && !contour.waterRegion) return (level-contour.low)/heightStep;
    if (heightStep) {
        if (level==contour.low && waterOwner==static_cast<int>(contour.waterRegion)) return LeftLayer;
        return level==contour.low+heightStep && !waterOwner ? RightLayer : RightLayer+1;
    }
    if (level!=contour.low) return LeftLayer-1;
    if (!waterOwner) return RightLayer;
    return waterOwner==static_cast<int>(contour.waterRegion) ? LeftLayer : RightLayer+1;
}

int BoundaryProfile::SurfaceLayer(const Contour& contour,BoundarySurfaceCell cell) const
{
    const int side=AdjacentSide(contour,cell);
    return SurfaceForSide(contour,side)==cell ? side : -1;
}

int BoundaryProfile::AdjacentSide(const Contour& contour,BoundarySurfaceCell cell) const
{
    return (heightStep ? cell.level<=contour.low : cell.waterOwner!=0) ? LeftLayer : RightLayer;
}

int BoundaryProfile::FrameSide(const CliffFrame& frame) const
{
    return (heightStep ? !frame.elevation : WetShoreFrame(frame)) ? LeftLayer : RightLayer;
}

std::optional<int> BoundaryProfile::ContactSide(const CliffShape& shape,const CliffFrame& frame,Point origin,
    Point near,int direction) const
{
    if (frame.slope) return {};
    if (matchFrameMaterial) return frame.CoversDrySide(direction) ? RightLayer : FrameSide(frame);
    const int side=SideOfCliff(shape,origin,near);
    if (side<0) return LeftLayer;
    if (side>0 && FrameSide(frame)==RightLayer) return RightLayer;
    return {};
}

BoundarySurfaceCell BoundaryProfile::SurfaceForSide(const Contour& contour,int side) const
{
    return {contour.low+heightStep*side,fillWater[side] ? static_cast<int>(contour.waterRegion) : 0};
}

BoundaryFill BoundaryProfile::MakeFill(const Contour& contour,int waterTile) const
{
    BoundaryFill fill;
    for (const auto side : {LeftLayer,RightLayer}) {
        const auto surface=SurfaceForSide(contour,side);
        fill[side]={surface.level,surface.waterOwner,fillWater[side] ? waterTile : 0};
    }
    return fill;
}

const BoundaryProfile& ProfileFor(BoundaryFamily family)
{
    constexpr int minimumStyleOffset=1, maximumStyleOffset=8;
    static constexpr BoundaryProfile cliff{BoundaryFamily::Cliff,{2,3,minimumStyleOffset,maximumStyleOffset,false},
        false,false,-1,4,false,true,false,{false,false}};
    static constexpr BoundaryProfile shore{BoundaryFamily::Shore,{3,2,minimumStyleOffset,maximumStyleOffset,true},
        true,true,BoundaryProfile::LeftLayer,0,true,false,true,{true,false}};
    static constexpr BoundaryProfile waterCliff{BoundaryFamily::WaterCliff,cliff.curve,
        false,false,BoundaryProfile::LeftLayer,4,false,false,false,{true,false}};
    for (const auto* profile : {&cliff,&shore,&waterCliff}) if (profile->family==family) return *profile;
    throw std::logic_error("unsupported vertical boundary family");
}

const BoundaryProfile& ProfileFor(const Contour& contour)
{
    if (contour.heightStep==0 && contour.waterRegion) return ProfileFor(BoundaryFamily::Shore);
    if (contour.heightStep!=4) throw std::logic_error("unsupported vertical boundary");
    return ProfileFor(contour.waterRegion ? BoundaryFamily::WaterCliff : BoundaryFamily::Cliff);
}
}
