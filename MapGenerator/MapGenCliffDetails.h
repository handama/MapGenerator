#pragma once
#include <utility>
#include <vector>

namespace MapGenContours {
struct DetailMotif {int tiles;std::vector<std::pair<int,int>> path;};
// Native 5--8-piece structures, checked as complete cliff images.
// Side lobes return to their line; the hook briefly reverses its heading.
inline const std::vector<DetailMotif>& CliffDetailMotifs() {
    static const std::vector<DetailMotif> motifs{
        {5, {{0,0}, {1,0}, {2,0}, {2,1}, {3,1}, {3,2}, {4,2}, {4,1}, {5,1}, {5,0}, {6,0}}},
        {5, {{0,0}, {1,0}, {2,0}, {2,-1}, {3,-1}, {3,-2}, {4,-2}, {4,-1}, {5,-1}, {5,0}, {6,0}}},
        {6, {{0,0}, {1,0}, {1,1}, {2,1}, {2,2}, {3,2}, {4,2}, {4,1}, {5,1}, {5,0}, {6,0}}},
        {8, {{0,0}, {1,0}, {1,1}, {2,1}, {2,2}, {3,2}, {3,3}, {4,3}, {4,2}, {4,1}, {5,1}, {5,0}, {6,0}}},
        {8, {{0,0}, {0,1}, {1,1}, {1,2}, {2,2}, {3,2}, {3,1}, {2,1}, {2,0}, {2,-1}, {3,-1}, {3,-2}, {4,-2}}},
    };
    return motifs;
}

// Unit height-boundary edges measured from the user's circle at (35,85).
// Short returns expose front and side faces within a rear-facing arc.
// Endpoints cover axial and digital diagonal arcs at the original scale.
inline const std::vector<std::vector<std::pair<int,int>>>& CliffReturnPaths() {
    static const std::vector<std::vector<std::pair<int,int>>> paths{
        {{0,0},{0,-1},{1,-1},{2,-1},{3,-1},{3,0},{3,1},{2,1},{2,2},{3,2},{4,2},{5,2},{5,1},{6,1},{6,0}},
        {{0,0},{-1,0},{-1,1},{-1,2},{0,2},{1,2},{2,2},{3,2},{3,1},{4,1},{5,1}},
        {{0,0},{1,0},{1,1},{2,1},{3,1},{4,1},{5,1},{5,2},{4,2}},
        {{0,0},{0,1},{0,2},{0,3},{1,3},{2,3},{2,2},{3,2},{3,3}},
        {{0,0},{0,-1},{1,-1},{1,0},{1,1},{1,2},{2,2},{3,2},{4,2},{4,3},{3,3}},
        {{0,0},{0,1},{1,1},{2,1},{3,1},{3,2},{2,2},{2,3},{2,4},{3,4},{4,4}},
        {{0,0},{0,1},{1,1},{2,1},{3,1},{4,1},{4,2},{3,2},{3,3},{4,3},{5,3}},
        {{0,0},{1,0},{2,0},{3,0},{4,0},{4,1},{3,1},{3,2},{4,2},{5,2},{6,2}},
    };
    return paths;
}
}
