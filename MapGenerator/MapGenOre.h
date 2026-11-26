#pragma once

namespace MapGenOre
{
    enum class Kind { Ore, Gems, Other, None };

    constexpr Kind OverlayKind(int overlay)
    {
        if (overlay >= 102 && overlay <= 121) return Kind::Ore;
        if (overlay >= 27 && overlay <= 38) return Kind::Gems;
        if ((overlay >= 127 && overlay <= 146) || (overlay >= 147 && overlay <= 166))
            return Kind::Other;
        return Kind::None;
    }

    // The editor counts every mineral overlay in the surrounding 3x3,
    // including the center and overlays of a different resource type.
    constexpr int SmoothData(int occupied)
    {
        constexpr int levels[] = {0, 0, 1, 3, 4, 6, 7, 8, 10, 11};
        return levels[occupied];
    }
}
