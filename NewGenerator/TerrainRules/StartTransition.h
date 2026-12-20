#pragma once

#include "../HeightField.h"
#include "../../MapGenerator/MapGenControls.h"
#include "../../MapGenerator/MapGenHillSurface.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace NewGenerator
{
// The owned cells are the hard buildable area. Outside it use the actual
// plot size as a length scale, even if several starts had to shrink together.
// The caller measures distance on its own graph (surface corners or cells).
class StartTransition {
    double radius_=0.;
    int reach_=1;
    std::uint32_t seed_;
public:
    StartTransition(std::span<const int> owner,std::uint32_t seed) : seed_(seed) {
        // The starting plan guarantees equal areas. For a compact start
        // keep at least the core side as the nominal transition width.
        const auto area=std::ranges::count(owner,0);
        if (!area) return;
        radius_=std::sqrt(std::max(area/std::numbers::pi,double(MapGenControls::MinimumStartingArea)));
        reach_=int(std::ceil(2*radius_));
    }

    int Reach() const { return reach_; }

    double Weight(Point p,int distance) const {
        if (distance>=reach_ || !radius_) return 1.;
        if (!distance) return 0.;
        // Change the width continuously around the plot, between half
        // and twice the nominal width. Each material has its own phase.
        const double x=p.x/radius_,y=p.y/radius_;
        const double variation=MapGenHills::Noise(x,y,seed_)+.5*MapGenHills::Noise(2*x,2*y,seed_^0x5A72Fu);
        const double width=radius_*std::exp2(std::clamp(2*variation,-1.,1.));
        const double t=std::min(1.,distance/width);
        return t*t*(3-2*t);
    }
};
}
