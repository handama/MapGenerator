#pragma once

#include "../HeightField.h"

namespace NewGenerator
{
// Dry side of the directed rim, or -1 for water, other layers and
// non-playable cells. The two entries describe the same cell before
// and after a proposed change of guide.
struct InteriorSides {
    int before=-1, after=-1;
};

// A necessary vacancy test for links that must still be paved.
// A positive answer makes no claim about turns, clearance or socket fit.
// Remember one free chain only as a certificate: it reserves no cells,
// adds no cost and can move whenever a new footprint hits it.
class PendingPassages {
public:
    explicit PendingPassages(const MapDomain& map);
    void Block(Point p) { blocked_[map_.Index(p)]=true; }
    void Add(std::size_t id,int step,const std::array<std::vector<Point>,2>& ends,std::span<const Point> hint);
    void Remove(std::size_t id) { pending_.erase(id); }
    bool Active() const { return !pending_.empty(); }
    // Accept the cells together, or release all of them on rejection.
    std::optional<std::size_t> Take(std::span<const Point> cells);

private:
    struct Link {
        int step;
        std::array<std::vector<Point>,2> ends;
        std::vector<Point> proof;
    };
    const MapDomain& map_;
    std::vector<bool> blocked_;
    std::map<std::size_t,Link> pending_;
    std::vector<Point> queue_;
    std::vector<std::size_t> parent_;
    bool Connected(Link& link);
};

// A soft placement signal on the current playable floors. Mark a cell
// only if its removal separates at least two substantial parts of that
// floor. Neither the cell nor a route through it is reserved.
std::vector<bool> MainFloorCuts(const MapDomain& domain,std::span<const int> labels,
    std::span<const int> sizes,int minimumArea);

// A projected grade may fit its two landings while its wings cut
// through a different passage. Test the complete set of new frames
// against the existing dry components, without selecting a route.
bool RetainsFloorLinks(const MapDomain& domain,std::span<const int> labels,
    const std::vector<bool>& occupied,const std::set<Point>& frames,std::size_t minimumArea);

// Compare surviving interior components at both cell and vertex
// centres. A cross fits a broad floor, a 2x2 square also sees an
// even-width opening. Neither test prescribes a point or a path.
bool RetainsMainInteriors(const MapDomain& domain,const std::set<Point>& sweep,
    const std::function<InteriorSides(Point)>& sides,std::size_t minimumArea,std::span<const Point> landings={});
}
