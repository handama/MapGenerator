#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace MapGenContours
{
    using Point = std::pair<int, int>;

    struct RimEdge {
        Point corner;
        int outward;
        bool operator==(const RimEdge& other) const {
            return corner == other.corner && outward == other.outward;
        }
    };

    inline Point RimLandCell(Point corner, int outward)
    {
        constexpr Point inside[] = {{0,0},{-1,0},{-1,-1},{0,-1}};
        return {corner.first + inside[outward].first, corner.second + inside[outward].second};
    }

    inline RimEdge CliffRimEdge(Point land, int outward)
    {
        constexpr Point corners[] = {{0,0},{1,0},{1,1},{0,1}};
        const auto [x,y] = corners[outward];
        return {{land.first+x,land.second+y},outward};
    }

    struct ContourSurface {
        int level = -1;
        bool wet = false;
    };

    enum class ContourFamily : uint8_t { LandCliff, WaterCliff, Shore, WaterLevel };

    struct ContourPlane {
        int low, high;
        bool operator==(const ContourPlane& other) const {
            return low == other.low && high == other.high;
        }
    };

    struct ContourEdge {
        RimEdge rim;
        ContourFamily family;
    };

    struct TerrainContour {
        ContourPlane plane;
        std::vector<ContourEdge> edges;
        bool closed = false;
    };

    struct ContourPosition {
        size_t contour, edge;
        bool operator==(const ContourPosition& other) const {
            return contour == other.contour && edge == other.edge;
        }
    };

    // The land/upper surface is on the inside of travel. Native ports bind
    // to positions on the traced curve, including across the seam of a ring.
    class ContourPlan {
    public:
        static ContourPlan Trace(int columns, int rows, const std::vector<ContourSurface>& surface);

        const std::vector<TerrainContour>& Contours() const { return contours_; }
        std::optional<ContourPosition> Locate(ContourPlane plane, RimEdge edge) const;
        std::optional<ContourPosition> Project(ContourPlane plane, Point terminal, int outward,
            std::optional<size_t> owner = {}) const;
        std::optional<ContourPosition> Advance(ContourPosition from, bool reverse) const;
        std::optional<size_t> Distance(ContourPosition from, ContourPosition to, bool reverse) const;
        const ContourEdge& Edge(ContourPosition at) const { return contours_[at.contour].edges[at.edge]; }

    private:
        struct EdgeKey {
            ContourPlane plane;
            RimEdge edge;
            bool operator==(const EdgeKey& other) const { return plane == other.plane && edge == other.edge; }
        };
        struct EdgeHash {
            size_t operator()(const EdgeKey& key) const;
        };
        std::vector<TerrainContour> contours_;
        std::unordered_map<EdgeKey, ContourPosition, EdgeHash> positions_;
    };
}
