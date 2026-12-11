#pragma once

#include <utility>

namespace MapGenConnections
{
    struct LocalSizeRect {
        int left = 0, top = 0, width = 0, height = 0;

        constexpr bool Defined() const { return width > 0 && height > 0; }

        // Project the cell into the editor's playable rectangle at its
        // actual elevation. Ramps have their own top-edge adjustment.
        constexpr bool Contains(int mapWidth, std::pair<int,int> at, int level, int ramp = 0) const {
            if (!Defined()) return false;
            const int topEdge = mapWidth + 2 * top;
            const int row = at.first + at.second;
            const int slopeEdge = ramp && row < level + topEdge + 4;
            return row > level + topEdge + slopeEdge
                && row <= level + topEdge + slopeEdge + 2 * height + 2
                && at.first - at.second < 2 * (left + width) - mapWidth
                && at.second - at.first < mapWidth - 2 * left;
        }
    };
}
