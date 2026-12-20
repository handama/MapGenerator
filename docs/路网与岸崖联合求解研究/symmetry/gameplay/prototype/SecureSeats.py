"""Preserve joint cuts and the planned entrance and exit of trail conversions."""

from pathlib import Path


def apply(copies, read, change, text):
    for key in (Path("PathClearance.cpp"), Path("RampPlan.cpp")):
        copies[key] = '#include "GradePair.h"\n' + copies[key]
    key = Path("RampPlan.cpp")
    code = copies[key]
    a = "    // Several stations and offsets project onto the same physical"
    code = change(
        code,
        a,
        """    const SymmetryStudy::Action action(ground);
    const auto imageId=SymmetryStudy::Companion(action,contours,id);
"""
        + a,
    )
    a = "        auto inserts=prior;"
    code = change(code, a, a + "\n        inserts.reserve(prior.size()+2);")
    a = "            placed.replacement.push_back({seat.wall+Offset(tangent,i),ramp.outward});"
    code = change(code, a, a + "\n" + text("SeatCut.inc"))
    a = "        if (!walks.KeepsWalks(ramp,upper,lower)) continue;"
    code = change(code, a, a + "\n" + text("SeatCheck.inc"))
    a = "        adjusted.push_back(ramp);"
    code = change(
        code,
        a,
        a
        + "\n        adjusted.push_back(mate);\n        clearance.insert(clearance.end(),image.reservation.begin(),image.reservation.end());",
    )
    a = "                held.Add(RampFrames(fixed.back()));"
    code = change(code, a, a + "\n                held.Add(RampFrames(fixed[fixed.size()-2]));")
    copies[key] = code

    gate = "        room.approach=[&](CliffPort p,int) { return space.Approach(At(p,ramp.origin)); };"
    copies[Path("TrailLayout.cpp")] = change(
        read("TrailLayout.cpp"),
        gate,
        """        // Both incident mouths are structural. Let the existing
        // vertex solver choose any legal interior between them.
        room.approach=[&](CliffPort p,int z) {
            const auto goal=z ? ramp.shape->upperLanding : ramp.shape->lowerLanding;
            return Across(p).cell==goal && space.Approach(At(p,ramp.origin));
        };
        const auto crossingSteps=RampWalk(ramp).size();
        room.accepts=[&](const TrailCrossing& crossing) {
            return crossing.walk.size()==crossingSteps &&
                crossing.walk.front()==ramp.shape->upperLanding && crossing.walk.back()==ramp.shape->lowerLanding;
        };""",
    )
