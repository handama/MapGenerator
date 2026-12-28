#pragma once

#include "CurveConnections.h"
#include "TerrainRules/BoundaryRules.h"

namespace NewGenerator
{
// A single revision of an embedded boundary graph. Each support is
// stored once. Its two directed uses link the left and right faces.
// Indices are local to this revision, never copied across an edit.
class CurveArrangement {
public:
    using Id=std::size_t;
    static constexpr Id none=static_cast<Id>(-1);
    struct Side {
        Id next=none,previous=none,face=none;
        // Only the orientation used by the original guide has a station.
        Id curve=none,station=none;
        bool fixed=false;
        // A required cell on the outer rim stops slides in both directions.
        // It is not a native seam and makes no claim on either face.
        bool heldBorder=false;
    };
    struct Label {
        std::optional<BoundarySurfaceCell> surface;
        bool disputed=false;
        void Observe(BoundarySurfaceCell incoming);
    };
    struct Face : Label {
        // One representative per boundary cycle. An island is an
        // additional cycle of the surrounding face, not another lake.
        std::vector<Id> cycles;
        Id conflict=none;
    };
    struct Arm {
        Id curve;
        bool first;
        BoundaryFamily family;
        int datum;
    };
    CurveArrangement(const MapDomain& domain,std::span<const Contour> guides,
        std::span<const FixedSeam> seams={},const std::vector<bool>& perimeterPins={},
        std::set<Point> landmarks={});

    // In the dual graph an edge crosses one possible guide step.
    // Include real fixture claims and optionally the vertices of
    // proposed connections, solely for comparing movable contacts.
    static CurveArrangement Barriers(const MapDomain& domain,const std::set<Point>& vertices={});
    bool Connected(Point first,Point last,std::span<const Point> release,
        const std::function<bool(RimEdge)>& supports) const;

    static Id Twin(Id side) { return side^1; }
    RimEdge Edge(Id side) const;
    const Side& Half(Id side) const { return sides_.at(side); }
    const Face& Region(Id face) const { return faces_.at(face); }
    const std::vector<Id>& Path(Id curve) const { return paths_.at(curve); }
    std::span<const Arm> Ends(Point vertex) const;
    bool OnPerimeter(Point vertex) const;
    // Face landmarks and representatives of the other cycles in the
    // incident faces. Shared by all projections of this embedding.
    const std::set<Point>& Landmarks() const { return landmarks_; }
    std::span<const Point> Witnesses(Id curve) const { return witnesses_.at(curve); }
    int ContactDistance(Point vertex,const FixtureLayout& layout,const std::set<RimEdge>& pins) const;
    std::optional<Point> UnboundReturn(Point vertex,const FixtureLayout& layout,const std::set<RimEdge>& pins) const;
    // For each alternative end on the same opening record the last
    // directed perimeter step from the original end. Stop at any
    // incidence outside [first,past) unless that end moves with this one.
    std::map<Point,RimEdge> BorderMoves(Point origin,Id curve,Id first,Id past,
        const std::set<Point>& movingEnds,const std::set<Id>& freeLoops) const;
    void Save(const std::filesystem::path& file) const;
    std::set<Point> FrameDivisions() const;
    SpaceConflict CheckSides() const;
    // After confirmation the directed incidence graph is fixed.
    SpaceConflict CheckPaving(const CurveArrangement& before) const;
    // Compare surviving directed curves, not per-revision face numbers.
    SpaceConflict CheckEnclosures(const CurveArrangement& before,std::span<const Id> retired) const;
    // Return the indices of unbound rings merged with their own
    // interior, or disposable tips left without a supporting face.
    std::vector<Id> JoinedLoops(const CurveArrangement& previous,const FixtureLayout& layout,
        std::span<const Contour> guides,std::span<const RimEdge> retained) const;
    const Arm* Incident(Point vertex,BoundaryFamily family,int datum,bool first) const;

    struct Bend {
        std::array<Id,2> before;
        std::array<RimEdge,2> after;
    };
    // Remove a point contact between compatible sectors by turning
    // one ordinary bend on its opposite diagonal. Fixed arcs never move.
    std::vector<Bend> SeparateTouches(const std::function<bool(const Bend&)>& allows) const;

    // Eliminate a pair of unbound three-way contacts by extending the
    // common third face between the others. All changes use the original
    // directed owners, including the sides whose geometry did not move.
    FootprintAvoidance JoinContacts(const MapDomain& domain,
        const std::function<bool(Point,Point,Id)>& conflict,const std::function<bool(RimEdge)>& pinned,
        const std::function<bool(Point,int)>& occupied,
        const std::function<bool(Point,Point)>& displaced) const;

    // A movable inner cycle can only translate in its enclosing face.
    std::optional<std::vector<RegionSpan>> OutsideLoop(Id curve,bool clockwise) const;

    // A face is a result of this embedding. No site or cell owns it.
    // Both its incident surfaces and its cycles change with the guides.
    std::vector<RegionSpan> Outside(std::span<const Point> vertices,
        const std::function<bool(Id,Id)>& canYield={}) const;

private:
    struct Vertex {
        std::array<Id,4> outgoing{none,none,none,none};
        std::vector<Arm> ends;
    };
    std::map<Point,Vertex> vertices_;
    std::vector<RimEdge> supports_;
    std::vector<Side> sides_;
    enum class Kind : unsigned char { Open, Ring, Optional };
    std::vector<Kind> kinds_;
    std::vector<std::vector<Id>> paths_;
    std::vector<Face> faces_;
    std::set<Point> landmarks_;
    std::vector<std::vector<Point>> witnesses_;
    void IndexWitnesses(const MapDomain& domain);
    struct Section { RegionSpan span; Id face; };
    std::vector<Section> sections_;

    CurveArrangement()=default;
    Id Containing(Point p) const;
    Id Add(RimEdge edge);
    void Close();
    void VisitRings(const Face& face,const std::function<void(std::span<const Id>,int)>& visit) const;
    void Describe(Id side,BoundarySurfaceCell surface);
};
}
