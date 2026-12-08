#pragma once

#include <algorithm>
#include <array>
#include <cstdlib>

namespace MapGenHighways
{
    // Directions use the same grid vectors as the trail and terrain port catalogues.
    enum Direction { North = 0, East = 2, South = 4, West = 6 };
    enum class Family { Road, End, Slope };
    constexpr int CellsPerBend = 30;
    constexpr int HighwayWidth = 3;
    constexpr int RetainingWallRise = 4;
    // Stations are measured downhill from the raw four-level edge. A
    // three-lane grade can move inside this window while retaining both
    // complete, flat approach rows.
    constexpr int ElevationGradeFirstRow = -2;
    constexpr int ElevationGradeLastRow = RetainingWallRise + 2;
    constexpr std::array<int, 4> ElevationGradeOffsets{{0, -1, 1, -2}};
    // The crest is station zero, followed by four grade rows and the toe.
    constexpr int HighwayGradeToe = RetainingWallRise+1;
    constexpr int ParallelClearCells = 20;
    constexpr int NearHighwayJoinSteps = 9;
    constexpr int MinimumDamageSpacing = 30;
    constexpr int MaximumDamageSpacing = 100;
    constexpr int DamagedRoadSlot(bool alongX) { return alongX ? 11 : 14; }

    struct HighwayRun { bool alongX; int line, first, last; };

    template<typename A, typename B>
    bool CrowdsParallelHighway(const A& a, const B& b)
    {
        const int separation = std::abs(a.line-b.line);
        return a.alongX == b.alongX && separation > 0 && separation < HighwayWidth+ParallelClearCells
            && (std::max)(a.first,b.first) <= (std::min)(a.last,b.last);
    }

    template<typename A, typename B, typename Runs>
    bool HasConnectedHighwayOffset(const A& a, const B& b, const Runs& runs)
    {
        const int station = (std::max)(a.first,b.first);
        const bool opposingEnds = (a.last == station && b.first == station)
            || (b.last == station && a.first == station);
        if (!opposingEnds) return false;
        // The two bends share a station. The transverse leg carries the
        // vehicle between them and there is no shared parallel straight.
        return std::any_of(runs.begin(),runs.end(),[&](const auto& across) {
            return across.alongX != a.alongX && across.line == station
                && across.first <= (std::min)(a.line,b.line) && across.last >= (std::max)(a.line,b.line);
        });
    }

    // Adjacent rows may continue a grade. A change of direction needs a
    // complete flat row at the top or bottom.
    constexpr bool HasSharpGradeReversal(int before, int seam, int after)
    {
        return (seam > before && seam > after) || (seam < before && seam < after);
    }

    struct Port { int x, y, direction, rise; };
    struct Piece
    {
        Family family;
        int slot;
        int centerX, centerY;
        std::array<Port, 4> road;
        int roadCount;
        std::array<Port, 2> trail = {};
        int trailCount = 0;
    };

    constexpr bool IsBend(const Piece& piece)
    {
        return piece.family == Family::Road && (piece.slot == 9 || piece.slot == 10 || piece.slot == 12 || piece.slot == 13);
    }

    // Port centers and local footprints were checked against the temperate
    // and snow teaching maps. Each paved center expands to three lanes when
    // validating a seam. Trail ports retain the native single-point convention.
    constexpr Piece Pieces[] = {
        {Family::Road, 0, 0,1, {{{0,1,West,0}, {0,1,East,0}}}, 2},
        {Family::Road, 1, 1,0, {{{1,0,North,0}, {1,0,South,0}}}, 2},
        {Family::Road, 2, 1,1, {{{0,1,West,0}, {2,1,East,0}, {1,0,North,0}, {1,2,South,0}}}, 4},
        {Family::Road, 3, 1,1, {{{0,1,West,0}, {2,1,East,0}, {1,0,North,0}, {1,2,South,0}}}, 4},
        {Family::Road, 4, 1,1, {{{0,1,West,0}, {2,1,East,0}, {1,0,North,0}, {1,2,South,0}}}, 4},
        {Family::Road, 5, 1,1, {{{0,1,West,0}, {2,1,East,0}, {1,2,South,0}}}, 3},
        {Family::Road, 6, 1,1, {{{0,1,West,0}, {1,0,North,0}, {1,2,South,0}}}, 3},
        {Family::Road, 7, 1,1, {{{0,1,West,0}, {2,1,East,0}, {1,0,North,0}}}, 3},
        {Family::Road, 8, 1,1, {{{2,1,East,0}, {1,0,North,0}, {1,2,South,0}}}, 3},
        {Family::Road, 9, 1,1, {{{1,0,North,0}, {3,1,East,0}}}, 2},
        {Family::Road,10, 2,1, {{{0,1,West,0}, {2,2,South,0}}}, 2},
        {Family::Road,11, 1,1, {{{0,1,West,0}, {3,1,East,0}}}, 2},
        {Family::Road,12, 1,2, {{{0,2,West,0}, {1,0,North,0}}}, 2},
        {Family::Road,13, 1,1, {{{2,1,East,0}, {1,3,South,0}}}, 2},
        {Family::Road,14, 1,1, {{{1,0,North,0}, {1,3,South,0}}}, 2},
        {Family::Road,15, 1,1, {{{0,1,West,0}, {3,1,East,0}}}, 2, {{{1,3,5,0}}}, 1},
        {Family::Road,16, 1,2, {{{0,2,West,0}, {3,2,East,0}}}, 2, {{{2,0,1,0}}}, 1},
        {Family::Road,17, 1,2, {{{0,2,West,0}, {3,2,East,0}}}, 2, {{{1,0,North,0}, {1,4,South,0}}}, 2},
        {Family::Road,18, 3,1, {{{3,0,North,0}, {3,3,South,0}}}, 2, {{{1,2,5,0}}}, 1},
        {Family::Road,19, 1,2, {{{1,0,North,0}, {1,3,South,0}}}, 2, {{{3,2,East,0}}}, 1},
        {Family::Road,20, 2,2, {{{2,0,North,0}, {2,3,South,0}}}, 2, {{{0,2,West,0}, {4,2,East,0}}}, 2},
        {Family::End, 0, 0,1, {{{0,1,West,0}}}, 1},
        {Family::End, 1, 1,0, {{{1,0,South,0}}}, 1},
        {Family::End, 2, 0,1, {{{0,1,East,0}}}, 1},
        {Family::End, 3, 1,0, {{{1,0,North,0}}}, 1},
        {Family::Slope, 0, 0,1, {{{0,1,West,0}, {0,1,East,1}}}, 2},
        {Family::Slope, 1, 1,0, {{{1,0,North,0}, {1,0,South,1}}}, 2},
        {Family::Slope, 2, 0,1, {{{0,1,West,1}, {0,1,East,0}}}, 2},
        {Family::Slope, 3, 1,0, {{{1,0,North,1}, {1,0,South,0}}}, 2},
    };

    constexpr int TileFor(const Piece& piece, int road, int end, int slope)
    {
        const int base = piece.family == Family::Road ? road : piece.family == Family::End ? end : slope;
        return base < 0 ? -1 : base + piece.slot;
    }
    constexpr bool InSet(int tile, int base, int count)
    {
        return base >= 0 && tile >= base && tile - base < count;
    }
}
