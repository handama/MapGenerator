#pragma once

#include "CliffRules.h"
#include <functional>

namespace NewGenerator
{
// One continuous sheet of ground. Only the listed cells may change.
// The perimeter of every opening and the extra anchors stay fixed.
// Four corner heights are in NW, NE, SE, SW order in map coordinates.
struct TrailSlope {
    struct Cell { Point at; std::array<int,4> heights; };
    std::vector<Cell> editable;
    std::vector<std::pair<Point,int>> anchors;
    int low,high;
    std::array<Point,2> preferredLandings;
};

struct TrailCrossing {
    std::vector<RampFrame> frames;
    PathFixture passage;
    std::vector<std::pair<Point,int>> clearance;
    std::vector<Point> walk; // high landing to low landing
};

// The public mouth needs room for the incident trail. Both cells of its
// native cross-section must land on a clear, level shelf. The caller may
// constrain sockets, protected cells and any additional structural seam.
struct TrailGradeSpace {
    std::function<bool(CliffPort,int)> approach;
    std::function<bool(CliffPort,int)> turnsAtLanding;
    std::function<bool(Point,int)> landing;
    std::function<bool(Point,int,int)> playable;
    std::function<bool(const TrailCrossing&)> accepts;
    // Keep the structural endpoints and crossing cost. The two-lane
    // road may use other sockets on this same ramp.
    bool preserveRampAccess=false;
    // Relative height of an incident bank beyond the actual frames
    // and the two required landing rows. Empty in art-only checks.
    std::function<int(Point)> bankHeight;
};

struct TrailGradeReport {
    std::array<int,2> landings{},available{};
    int changedVertices=0,changedCells=0,flatParts=0,bends=0,landingTurns=0;
};

std::optional<TrailCrossing> SolveTrailSurface(const CliffRules& rules,const TrailSlope& slope,
    const TrailGradeSpace& space,TrailGradeReport& report);

// Attach a grade to the existing structural opening. The cliff wings,
// ownership and original footprint are outside the editable sheet.
std::optional<RampShape> SolveTrailGrade(const CliffRules& rules,const RampShape& ramp,
    const TrailGradeSpace& space,TrailGradeReport& report);

// Decode only the supplied physical frames. No candidate solution or
// route is consulted when recovering the two external sockets.
std::array<CliffPort,2> ReadTrailGrade(const CliffRules& rules,std::span<const RampFrame> physical,int low,int high);
}
