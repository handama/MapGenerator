#include "MapGenContourPlan.h"
#include "MapGenContourPath.h"

namespace MapGenContours
{
size_t ContourPlan::EdgeHash::operator()(const EdgeKey& key) const
{
    const auto [x,y] = key.edge.corner;
    return uint32_t(x)*73856093u ^ uint32_t(y)*19349663u ^ uint32_t(key.edge.outward)*83492791u
        ^ uint32_t(key.plane.low)*2654435761u ^ uint32_t(key.plane.high)*40503u;
}

ContourPlan ContourPlan::Trace(int columns, int rows, const std::vector<ContourSurface>& surface)
{
    ContourPlan result;
    if (columns <= 0 || rows <= 0 || surface.size() != static_cast<size_t>(columns)*rows) return result;

    std::vector<std::pair<ContourPlane, ContourEdge>> edges;
    std::unordered_map<EdgeKey, size_t, EdgeHash> byEdge;
    const auto add = [&](Point first, int outward, const ContourSurface& a, const ContourSurface& b) {
        if (a.level < 0 || b.level < 0 || (a.level == b.level && a.wet == b.wet)) return;
        // At a shore the dry cell takes the place of the upper cell.
        const bool bank = a.level == b.level;
        const bool flip = bank ? a.wet : a.level < b.level;
        const auto& high = flip ? b : a;
        const auto& low = flip ? a : b;
        constexpr Point neighbor[]{{0,-1},{1,0},{0,1},{-1,0}};
        const auto [dx,dy] = neighbor[outward];
        const auto [x,y] = first;
        const RimEdge rim = flip ? CliffRimEdge({x+dx,y+dy},outward^2) : CliffRimEdge(first,outward);
        const ContourPlane plane{low.level,high.level};
        const auto family = bank ? ContourFamily::Shore : high.wet ? ContourFamily::WaterLevel
            : low.wet ? ContourFamily::WaterCliff : ContourFamily::LandCliff;
        byEdge.emplace(EdgeKey{plane,rim},edges.size());
        edges.emplace_back(plane,ContourEdge{rim,family});
    };
    for (int y = 0; y < rows; ++y) for (int x = 0; x < columns; ++x) {
        const auto index = static_cast<size_t>(y)*columns+x;
        const auto& cell = surface[index];
        if (cell.level < 0) continue;
        if (x+1 < columns) add({x,y},1,cell,surface[index+1]);
        if (y+1 < rows) add({x,y},2,cell,surface[index+columns]);
    }

    const size_t stop = edges.size();
    const auto neighbor = [&](size_t index, bool reverse) {
        const auto& [plane, edge] = edges[index];
        const auto next = NextCliffRimEdge(edge.rim,reverse,[&](RimEdge candidate) {
            return byEdge.find({plane,candidate}) != byEdge.end();
        });
        return next ? byEdge.at({plane,*next}) : stop;
    };
    std::vector<size_t> next(stop,stop);
    std::vector<bool> incoming(stop,false), consumed(stop,false);
    for (size_t i = 0; i < stop; ++i) {
        const size_t target = neighbor(i,false);
        // A corner shared by diagonal cells must agree in both directions.
        if (target == stop || neighbor(target,true) != i) continue;
        next[i] = target;
        incoming[target] = true;
    }

    result.positions_.reserve(stop);
    const auto trace = [&](size_t first) {
        if (consumed[first]) return;
        TerrainContour contour{edges[first].first,{},false};
        size_t at = first;
        while (at != stop && !consumed[at]) {
            consumed[at] = true;
            const auto& edge = edges[at].second;
            result.positions_.emplace(EdgeKey{contour.plane,edge.rim},
                ContourPosition{result.contours_.size(),contour.edges.size()});
            contour.edges.push_back(edge);
            at = next[at];
        }
        contour.closed = at == first;
        result.contours_.push_back(std::move(contour));
    };
    for (size_t i = 0; i < stop; ++i) if (!incoming[i]) trace(i);
    for (size_t i = 0; i < stop; ++i) trace(i);
    return result;
}

std::optional<ContourPosition> ContourPlan::Locate(ContourPlane plane, RimEdge edge) const
{
    const auto found = positions_.find({plane,edge});
    if (found == positions_.end()) return {};
    return found->second;
}

std::optional<ContourPosition> ContourPlan::Project(ContourPlane plane, Point terminal,
    int outward, std::optional<size_t> owner) const
{
    if (outward < 0 || outward >= 4) return {};
    std::optional<ContourPosition> position;
    ProjectCliffPortToRim(terminal,outward,[&](RimEdge edge) {
        const auto candidate = Locate(plane,edge);
        if (!candidate || (owner && candidate->contour != *owner)) return false;
        position = *candidate;
        return true;
    });
    return position;
}

std::optional<ContourPosition> ContourPlan::Advance(ContourPosition from, bool reverse) const
{
    const auto& contour = contours_[from.contour];
    const size_t last = contour.edges.size()-1;
    if (reverse && from.edge > 0) return ContourPosition{from.contour,from.edge-1};
    if (!reverse && from.edge < last) return ContourPosition{from.contour,from.edge+1};
    if (!contour.closed) return {};
    return ContourPosition{from.contour,reverse ? last : 0};
}

std::optional<size_t> ContourPlan::Distance(ContourPosition from, ContourPosition to, bool reverse) const
{
    if (from.contour != to.contour) return {};
    if (reverse) std::swap(from,to);
    if (to.edge >= from.edge) return to.edge-from.edge;
    const auto& contour = contours_[from.contour];
    if (!contour.closed) return {};
    return contour.edges.size()-from.edge+to.edge;
}
}
