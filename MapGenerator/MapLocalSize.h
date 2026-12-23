#pragma once

#include <utility>

namespace MapGenConnections
{
    // Physical map in generator coordinates. LocalSize clips gameplay
    // separately and never determines whether a native frame exists.
    struct MapDiamond {
        int width, height;
        constexpr std::pair<int,int> AxisRange(int row) const {
            const int first = 1 + (row < width ? width - row : row - width);
            const int a = width + row - 1, b = width + 2 * height - row;
            return {first, a < b ? a : b};
        }
        constexpr bool Contains(int x, int y) const {
            const auto row = AxisRange(y);
            return row.first <= x && x <= row.second;
        }
        constexpr bool PerimeterCell(int x, int y) const {
            const auto row = AxisRange(y);
            return row.first <= row.second && (x == row.first || x == row.second);
        }
    };

    struct LocalSizeRect {
        int left = 0, top = 0, width = 0, height = 0;

        constexpr bool Defined() const { return width > 0 && height > 0; }

        // FA2sp CIsoView/Body.DrawObjects.cpp: the thin upper line is
        // 75 px below the thick line. Relative to the cell centre the
        // four lines are fixed. Only the projected cell moves with Z.
        // Ramp offsets follow GetRampYOffset, including half steps.
        static constexpr int CenterRise(int ramp) {
            if (ramp >= 13 && ramp <= 16) return 15;
            if ((ramp >= 1 && ramp <= 4) || (ramp >= 9 && ramp <= 12) ||
                (ramp >= 17 && ramp <= 20)) return 15 / 2;
            return 0;
        }
        constexpr bool Contains(int mapWidth, std::pair<int,int> at, int level, int ramp = 0) const {
            if (!Defined()) return false;
            const int x = 30 * (mapWidth + at.first - at.second);
            const int y = 15 * (at.first + at.second - mapWidth - level) - CenterRise(ramp);
            const int thinTop = 30 * top;
            const int bottom = 30 * (top + height) + 45;
            return 60 * left < x && x < 60 * (left + width)
                && thinTop < y && y < bottom;
        }
    };
}
