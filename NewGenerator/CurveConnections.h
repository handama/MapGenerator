#pragma once

#include "ContourEdit.h"
#include <algorithm>
#include <cstdlib>
#include <unordered_map>
#include <string>
#include <ranges>
#include "TerrainRules/CliffRules.h"

namespace NewGenerator
{
struct CurveConnection {
    std::size_t contour;
    int datum;
    CurveCut cut;
    std::array<CliffPort,2> ports;
    int straightApproach=0;
    int approach=CliffPortApproach;
    // A terminal joins an open arc to one socket. A through insertion
    // owns both sockets and the enclosed interval of the same curve.
    enum class End { Through, Start, Finish } end=End::Through;
    // Centered rows, nearest first. The fixed piece owns the declaration.
    std::span<const int> seatWidths{};
    bool Uses(int i) const { return end==End::Through || (i==1)==(end==End::Start); }
    bool Through() const { return end==End::Through; }
};

// A failed projection reports the cell and the claim that excluded it.
struct SpaceConflict {
    Point cell{};
    const char* reason=nullptr;
    explicit operator bool() const { return reason!=nullptr; }
    std::string Describe() const;
};

// Fixed bodies are exclusive. Ordinary pavement can serve several
// sockets on the same plane. A raised deck leaves its lower plane free.
struct FixedSeam {
    RimEdge edge;
    int leftLevel, rightLevel, leftWater, rightWater;
};

// One through wall, with the same native cliff family at both ports.
// Its source arc supplies the incident regions when the guides are joined.
struct FixedWall {
    RimEdge source;
    std::vector<RimEdge> through;
    BoundaryFamily family;
    int datum;
    std::set<Point> outline{};
    bool Wet() const { return family==BoundaryFamily::WaterCliff; }
};

// A physical plane belongs to an entire native part or road interval.
// The spatial index refers only to its owners. It cannot set the
// surface, elevation or water membership of any map cell.
class FixturePlanes {
public:
    struct Part {
        int datum;
        std::vector<Point> footprint;
    };
    void Add(int datum,std::vector<Point> footprint);
    template<class Frames,class Project>
    void AddSections(Point origin,const Frames& frames,Project project) {
        std::map<int,std::vector<Point>> sections;
        for (const auto& frame : frames) sections[project(frame)].push_back(origin+frame.offset);
        for (auto& [z,points] : sections) Add(z,std::move(points));
    }
    void AddFrames(Point origin,int datum,std::span<const RampFrame> frames);
    void Include(const FixturePlanes& other);
    void Clip(MapBounds bounds);
    const auto& Parts() const { return parts_; }
    bool empty() const { return parts_.empty(); }
    std::size_t size() const { return owners_.size(); }
    bool contains(Point p) const { return owners_.contains(p); }
    bool Meets(Point p,int datum) const;
    std::optional<int> Plane(Point p) const;
    bool Reaches(Point p,int datum) const;
    // Along a shortest transversal the first and last edges touch
    // occupied faces. Only interior edges can carry ordinary dividers.
    static int InteriorEdges(Point a,Point b) {
        return std::max(0,std::abs(a.x-b.x)+std::abs(a.y-b.y)-2);
    }
    bool SharesSurface(Point p,int level) const {
        for (const auto& part : parts_) if (part.datum==level)
            for (auto face : part.footprint) if (!InteriorEdges(p,face)) return true;
        return false;
    }
    auto Cells() const {
        return owners_ | std::views::transform([this](const auto& entry) {
            return std::pair{entry.first,parts_[entry.second].datum};
        });
    }
private:
    std::vector<Part> parts_;
    std::multimap<Point,std::size_t> owners_;
};

// Native socket reservations have a height where they pass below
// a deck. A flat apron also needs room at the end of its approach.
struct SocketRoom {
    FixturePlanes upper,aprons;
    // Geometric room for turns along a flat approach. This is a
    // placement preference, never a reservation of native cells.
    std::set<Point> flatArms;
    std::set<Point> ApronEnvelope() const;
    std::set<Point> ApronEnvelope(int reach) const;
    // The exposed low side is dry only when the port requires it.
    FixturePlanes dryFeet;
    static bool Conflicts(int landing,int apron);
};

// An independent native footprint, with no boundary cut or fictitious ports.
struct FixedTerrainPiece {
    Point origin;
    std::span<const RampFrame> frames;
    int datum;
    bool onWater=false;
    bool Contains(Point at) const {
        return std::ranges::find(frames,at-origin,&RampFrame::offset)!=frames.end();
    }
};

struct FixedSpace {
    SocketRoom room;
    std::vector<FixedWall> walls;
    std::set<Point> body;
    std::set<Point> clearance;
    // A deck on the overlay plane occupies structural space. Its
    // supporting boundary still has to be built on the tile plane.
    std::set<Point> overlays;
    // A deck can pass above a flat contact, but cannot use a sloped
    // or boundary frame as its floor, even on a different plane.
    std::set<Point> uneven;
    void OccupyFrame(Point origin,const RampFrame& frame) {
        const auto at=origin+frame.offset;
        Occupy(at);
        if (frame.slope || frame.wing) uneven.insert(at);
    }
    // A structural footprint can extend beyond its tile frames. Only
    // the socket whose opening uses that face can supply a native mate.
    std::set<Point> socketFaces;
    void OccupyOverlay(Point p) { Occupy(p); overlays.insert(p); }
    std::map<CliffPort,std::set<Point>> portSpace;
    void ReserveMouth(CliffPort mouth,int width);
    void ReserveMouths(const PathFixture& shape,Point origin);
    // A dry approach displaces a shore. Its flat cells can still
    // serve two compatible fixtures, so it is not an exclusive body.
    std::set<Point> apron;
    bool Blocks(Point p) const { return body.contains(p) || clearance.contains(p); }
    void Occupy(Point p) { body.insert(p); }
    void Clip(MapBounds bounds);
    bool VisibleAt(MapBounds bounds,Point offset={}) const;
    std::set<Point> Claims() const {
        auto cells=body;
        cells.insert(clearance.begin(),clearance.end());
        return cells;
    }
    std::vector<FixedTerrainPiece> mounted;
    const FixedTerrainPiece* MountAt(Point p) const {
        for (const auto& mount : mounted) if (mount.Contains(p)) return &mount;
        return nullptr;
    }
    bool InUse(Point p) const { return body.contains(p) || landings.contains(p); }
    // A retained boundary under an overlay has a declared landing
    // on its inward normal. Its side must survive the reattachment.
    std::optional<Point> InwardLanding(RimEdge edge) const;
    // Every uninterrupted span keeps its supporting tier, but its
    // contact with a boundary on that tier is free to move.
    bool HoldsTier(Point p) const { return overlays.contains(p) || overhead.contains(p); }
    bool SurfaceBody(Point p) const { return body.contains(p) && !overlays.contains(p); }
    bool SurfaceUse(Point p,int level) const {
        return landings.contains(p) || SurfaceBody(p) || HitsOverhead(p,level);
    }
    FixturePlanes landings,overhead;
    // Actual cells whose sight lines must stay clear, on their own
    // plane. A ground overlay has no entry in overhead.
    std::vector<FixturePlanes::Part> exposed;
    // Only the actual clear steps of a fixed walk need the six
    // cliff-back probes. A projected road surface may be immune.
    std::vector<std::pair<Point,int>> treads;
    // Projected sight limits on bridge landings, including paved lanes.
    // A cell at or above this height would cover the landing.
    std::vector<std::pair<Point,int>> landingViews;
    // A crossing requires contact anywhere on the interval. Its
    // station follows the edited curve until the final connection.
    std::vector<CurveCrossing> crossings;

    // Record the two faces of the fixed edge separately from the
    // adjacent socket. The outgoing ordinary arc remains editable.
    FixturePlanes faces;
    std::set<Point> sockets;
    // Actual subcell and exposed socket heights for line of sight.
    // A measured height is not a request to repaint the ground.
    FixturePlanes tops;
    int Top(Point p) const {
        int z=-1;
        for (const auto* plane : {&tops,&faces,&landings})
            if (auto height=plane->Plane(p)) z=std::max(z,*height);
        return z;
    }
    // A through port must leave the map boundary beyond the seam.
    // The other face is a domain query only. It is not a fixed low cell.
    std::set<Point> socketPeers;
    SpaceConflict SocketConflict(const MapDomain& domain) const;
    bool HasSocketRoom(const MapDomain& domain) const { return !SocketConflict(domain); }
    // Project a declared outgoing arm before the editable arc has been
    // rejoined. Same-level arms may share a corner on their common rim.
    FixturePlanes approaches;
    void ReservePort(CliffPort port,int high,int low,std::span<const int> widths={},bool flatApron=false,int straight=0,bool wetFoot=false);
    void ReservePorts(const CurveConnection& arc,int high) {
        for (int i=0; i<2; ++i) if (arc.Uses(i))
            ReservePort(arc.ports[i],high,arc.datum,arc.seatWidths);
    }
    using Mates=std::array<std::pair<CliffPort,CliffPort>,2>;
    // A seat may cover the last available face of a nearby contact
    // without overlapping its body. Use only as a placement preference.
    bool CrowdsContacts(const std::set<Point>& points) const {
        for (auto p : points) if (SurfaceBody(p) || clearance.contains(p) || landings.contains(p)
            || approaches.contains(p) || room.aprons.contains(p)) return true;
        return false;
    }
    bool CrowdsApron(const FixedSpace& proposal) const;
    bool BesideLanding(const FixedSpace& proposal) const;
    bool MeetsOtherApproach(const MapDomain& domain,const FixedSpace& proposal,const Mates* mates=nullptr) const;
    SpaceConflict ApproachConflict(const FixedSpace& other,const Mates* mates=nullptr) const;
    // A complete proposal is tested against the same declarations as
    // the next one, including its sockets on both sides of the seam.
    SpaceConflict PlacementConflict(const MapDomain& map,const FixedSpace& proposal,const Mates* mates=nullptr) const;
    SpaceConflict OccludedSocket(const FixedSpace& other) const;
    bool AllowsApproaches(const FixedSpace& other) const { return !ApproachConflict(other); }
    int Distance(Point p) const;
    bool Matches(Point p,int level) const {
        const auto agrees=[&](const FixturePlanes& parts) {
            const auto plane=parts.Plane(p);
            return !plane || *plane==level;
        };
        return agrees(faces) && agrees(landings);
    }
    bool HitsOverhead(Point p,int top) const { return overhead.Reaches(p,top); }
    SpaceConflict Conflict(Point p,int level) const;
    SpaceConflict Conflict(const FixedSpace& other) const;
    bool Free(Point p,int level) const { return !Conflict(p,level); }
    bool Fits(const FixedSpace& other) const { return !Conflict(other); }
    void Add(const FixedSpace& space) {
        room.upper.Include(space.room.upper);
        room.aprons.Include(space.room.aprons);
        room.flatArms.insert(space.room.flatArms.begin(),space.room.flatArms.end());
        room.dryFeet.Include(space.room.dryFeet);
        walls.insert(walls.end(),space.walls.begin(),space.walls.end());
        body.insert(space.body.begin(),space.body.end());
        clearance.insert(space.clearance.begin(),space.clearance.end());
        overlays.insert(space.overlays.begin(),space.overlays.end());
        uneven.insert(space.uneven.begin(),space.uneven.end());
        socketFaces.insert(space.socketFaces.begin(),space.socketFaces.end());
        for (const auto& [port,area] : space.portSpace)
            portSpace[port].insert(area.begin(),area.end());
        apron.insert(space.apron.begin(),space.apron.end());
        mounted.insert(mounted.end(),space.mounted.begin(),space.mounted.end());
        landings.Include(space.landings);
        overhead.Include(space.overhead);
        exposed.insert(exposed.end(),space.exposed.begin(),space.exposed.end());
        treads.insert(treads.end(),space.treads.begin(),space.treads.end());
        landingViews.insert(landingViews.end(),space.landingViews.begin(),space.landingViews.end());
        crossings.insert(crossings.end(),space.crossings.begin(),space.crossings.end());
        faces.Include(space.faces);
        approaches.Include(space.approaches);
        tops.Include(space.tops);
        sockets.insert(space.sockets.begin(),space.sockets.end());
        socketPeers.insert(space.socketPeers.begin(),space.socketPeers.end());
    }
};

// A physical object may carry a road and a boundary. Socket numbers
// are local to their own family. A through cut consumes two sockets.
struct FixtureSocket {
    CurveId::Family family;
    std::size_t port;
    auto operator<=>(const FixtureSocket&) const = default;
};

// Only the two actual terminals of an ordinary stretch grant access.
// A geometry match on a different object does not grant access.
struct SocketKey {
    FixtureId owner;
    CliffPort port;
    auto operator<=>(const SocketKey&) const = default;
};

struct SocketJoin {
    CurveId line;
    SocketKey key;
    auto operator<=>(const SocketJoin&) const = default;
};

struct ArcAccess {
    std::array<std::optional<SocketKey>,2> ends{};
    bool Uses(const SocketKey& key) const { return ends[0]==key || ends[1]==key; }
};

CurveConnection TerminalConnection(std::size_t id,const Contour& line,CliffPort port,bool first);
class CurveArrangement;
// The first trace includes both incident edges of one shared interval.
bool OrderedGuideContact(std::span<const RimEdge> run,std::span<const RimEdge> other);
struct TerminalFit;
struct BorderEdit {
    const CurveArrangement& graph;
    FootprintAvoidance& changes;
    const TerminalFit* support=nullptr;
};
// Placement and attachment both use the same interval between
// consecutive actual contacts. Pending ends meet at their common
// vertex, without fixing that vertex at its old position.
struct TerminalFit {
    std::size_t separated=0,unreachable=0;
    bool displaced=false;
    std::size_t length=0;
    int offset=0,reverse=0;
    // Reuse only within an additive projection of this same graph.
    // Each witness is a guide, not a reserved path or a selected tile.
    using Ends=std::tuple<std::size_t,RimEdge,RimEdge>;
    std::map<Ends,std::vector<RimEdge>> routes;
    std::size_t intersections=0,ordered=0;
    // A measured connection between declared contacts takes
    // precedence over the envelope of a still mobile junction.
    auto Rank(bool crowded=false,bool missesGuide=false) const {
        // A lane order certifies a complete projection only when every
        // contact has one. A remaining crossing forces an exchange and
        // can invalidate any local two-strand ordering in that projection.
        const auto uncertified=intersections==ordered ? 0 : intersections;
        // A preferred bend may cost extra length, never a blocked arm,
        // unproved intersection, separated face or crowded landing.
        return std::tuple{unreachable,uncertified,separated,crowded,missesGuide,length+reverse,reverse,ordered,offset};
    }
};
std::optional<TerminalFit> MeasureTerminals(const MapDomain& domain,std::span<const Contour> guides,
    std::span<const RimEdge> retained,const CurveArrangement& graph,
    const TerminalFit& previous,Point shift,const TerminalFit* best,bool requireReachable=false);
// Reattach the registered ends without changing any retained crossing.
// The old guide is a preference. Physical frames, ports and the already
// connected portions of the other curves come from the shared layout.
SpaceConflict ReconnectTerminals(const MapDomain& domain,std::span<Contour> guides,
    std::span<const RimEdge> retained,std::optional<BorderEdit> border={});

class FixtureObstacles {
public:
    explicit FixtureObstacles(const FixtureLayout& layout);
    ArcAccess Between(CurveId line,CliffPort first,CliffPort last) const;
    bool OwnsFrame(Point p,const std::array<CliffPort,2>& sockets) const;
    std::optional<SocketKey> Socket(CurveId line,CliffPort mate) const;
    // While paving, the native occupancy index is the authority.
    // Clearing a middle interval leaves both old contacts intact.
    template<class IsJoined>
    bool Blocks(Point p,const ArcAccess& active,IsJoined joined) const {
        const auto it=coverage_.find(p);
        if (it==coverage_.end()) return false;
        const auto& place=it->second;
        bool blocked=place.solid;
        for (const auto& use : place.users) {
            if (active.Uses(use.key)) {
                if (place.socketFace && place.owner==use.key.owner) blocked=false;
            } else if (!use.line || !joined(*use.line,Across(use.key.port))) return true;
        }
        return blocked;
    }
    // A center socket declares the physical first row of its mate.
    // Only a live, unjoined connection needs the row. Side sockets
    // declare alternative turning space instead of a full cross-section.
    bool RequiresFrame(Point p,const ArcAccess& active={}) const {
        const auto it=coverage_.find(p);
        return it!=coverage_.end() && std::ranges::any_of(it->second.users,[&](const auto& use) {
            return use.line && use.key.port.side==CliffPort::Center && !active.Uses(use.key);
        });
    }
    bool HoldsTier(Point p) const {
        const auto it=coverage_.find(p);
        return it!=coverage_.end() && (it->second.overlay || it->second.ceiling.has_value());
    }
    bool ReachesCeiling(Point p,int level) const {
        const auto it=coverage_.find(p);
        return it!=coverage_.end() && it->second.ceiling && level>=*it->second.ceiling;
    }
    bool GuideBlocked(Point p,const ArcAccess& active) const {
        const auto it=coverage_.find(p);
        return it!=coverage_.end() && (it->second.landing || Blocks(p,active));
    }
    template<class Visit>
    void VisitBlocked(Visit visit) const {
        for (const auto& [p,claim] : coverage_) if (claim.solid || claim.landing || !claim.users.empty()) visit(p);
    }
    bool Blocks(Point p,const ArcAccess& active={}) const {
        return Blocks(p,active,[](CurveId,CliffPort) {return false;});
    }
private:
    struct Claim {
        SocketKey key;
        std::optional<CurveId> line;
    };
    struct Occupation {
        bool solid=false,socketFace=false,landing=false,overlay=false;
        std::optional<int> ceiling;
        std::optional<FixtureId> owner;
        std::vector<Claim> users;
    };
    struct CellHash {
        std::size_t operator()(Point p) const noexcept {
            return unsigned(p.x)*73856093u ^ unsigned(p.y)*19349663u;
        }
    };
    std::unordered_map<Point,Occupation,CellHash> coverage_;
    std::set<SocketKey> declared_;
    std::map<std::pair<CurveId,CliffPort>,SocketKey> connected_;
};

struct CurveTip {
    CurveId curve;
    std::size_t binding;
    int side;
    auto operator<=>(const CurveTip&) const = default;
};

struct FixedFixture : FixedSpace {
    std::map<FixtureSocket,CurveTip> ports;
};

struct CurveBinding {
    FixtureId owner;
    std::size_t port;
    CurveConnection arc;
    bool stop=false;
    // Before the incident guides are rejoined the original crossing
    // identifies the place in the order, the displaced seam its true
    // geometry. The two actual ports stay the same after re-indexing.
    struct Projection {
        RimEdge source;
        std::vector<RimEdge> seam;
    };
    std::optional<Projection> projection{};
    std::size_t Socket(int side) const { return port+(arc.Through() ? side : 0); }
};

struct CurveEnd {
    enum Kind { Edge, Stop, Connected, Pending };
    Kind kind=Edge;
    std::optional<std::size_t> binding;
};

// Half-open stations of one ordinary stretch. A ring with no bindings
// stays closed. A through cut on a ring exposes two ends on that object.
struct CurveStretch {
    int first,past;
    std::array<CurveEnd,2> ends;
};

struct CurveRecord {
    int stations;
    bool closed;
    std::vector<CurveBinding> links;
    std::array<CurveEnd::Kind,2> freeEnds{CurveEnd::Edge,CurveEnd::Edge};
    // Only the intervals running on the surface during placement.
    // A new record replaces their footprint when the axis is split.
    std::shared_ptr<const FixturePlanes> strip;
    std::vector<CurveStretch> Stretches() const;
};

// Boundary numbers and stations can change after a split. Carry every
// through fixture to its new owner. Terminals are rebound at the new ends.
FixtureLayout::Curves ReindexPassages(const MapDomain& map,std::span<const Contour> relief,
    std::span<const Contour> banks,bool resolve);

struct SourceInterval {
    bool bank;
    std::size_t guide, station, length;
    // Half-open range on the original guide, unwrapped across a closed seam.
    std::size_t first,past;
};

struct BoundaryJunction {
    const JunctionShape* shape;
    Point origin;
    int datum;
    std::vector<FixedSeam> seams;
    std::vector<CurveConnection> bindings;
    std::vector<SourceInterval> sources{};
    FixedSpace Space() const;
};

// The layout and the lines it indexes are one revision. Its sockets
// still identify the source of an arm even if every edge moved.
struct BoundaryRevision {
    const FixtureLayout& layout;
    std::span<const Contour> lines;
};
void CaptureJunctionSources(std::span<BoundaryJunction> junctions,std::span<const Contour> relief,
    std::span<const Contour> shores,std::span<const Contour> originalRelief,std::span<const Contour> originalBanks,
    std::optional<BoundaryRevision> before={});
void BindJunctions(const MapDomain& domain,std::span<BoundaryJunction> junctions,
    std::span<const Contour> relief,std::span<const Contour> shores);
std::set<RimEdge> FixedSeamEdges(std::span<const BoundaryJunction> junctions);
// A change in ownership separates two open arcs at their common
// vertex. Only a fixed seam consumes edges of the original guide.
std::vector<Contour> CutFixedSeams(std::vector<Contour> contours,std::span<const BoundaryJunction> junctions,
    const std::set<RimEdge>* shared=nullptr,std::set<RimEdge> internal={});
struct CurveInsertion {
    CurveConnection connection;
    std::vector<RimEdge> replacement;
    std::vector<Point> reservation;
    struct Side {
        // These are offsets projected from the actual fixture. Their
        // attachment follows the connection even if its rim is split.
        std::vector<Point> landings;
        std::vector<Point> support;
    };
    std::array<Side,2> sides;
    // A seated fixture contributes an invariant, not a fresh request
    // to clear the neighbourhood of every landing on each edit.
    bool retainLandings=false;
    // The cut still refers to the source arc. Translate only the
    // physical proposal, including any attachments already declared.
    void Translate(Point d);
};

// True when the insertions need joint interface movement rather than
// independent ConnectCut edits. Returns false and sets invalid when a
// basic cut/replacement contract fails.
bool InsertionCoupled(const HeightField& ground,std::span<const Contour> contours,
    std::span<const CurveInsertion> inserts,const CurveRegionValues* wet,bool& invalid,int* reason=nullptr);

// A through fixture keeps its original cut and its physical stamp together.
struct FixedBoundaryPiece {
    Point origin;
    std::span<const RampFrame> frames;
    CurveInsertion arc;
};

CliffPort PortAtEdge(const RimEdge& edge,bool entering);
RimEdge ApproachEdge(CliffPort port,int distance);
// Native entry and exit own both ends of an inclusive directed interval.
template<class Station>
std::optional<CurveCut> AnchorCurveInsertion(std::span<const Station> guide,Station start,Station finish,bool closed)
{
    const auto entry=std::ranges::find(guide,start),exit=std::ranges::find(guide,finish);
    if (entry==guide.end() || exit==guide.end()) return {};
    const int first=static_cast<int>(entry-guide.begin()),last=static_cast<int>(exit-guide.begin());
    if (last<first && !closed) return {};
    return CurveCut{first,last+(last<first ? static_cast<int>(guide.size()) : 0)};
}

// Resolve the required ordinary arc between adjacent, movable interfaces.
// Offsets are normal to each interface, in the order of the input contacts.
struct CurveProjection {
    Point offset{};
    CurveCut window{}; // available source vertices, unwrapped about the original station
    std::array<std::optional<std::size_t>,2> neighbours;
    FixedSpace::Mates Mates(const CurveConnection& seat,std::span<const CurveConnection> current) const;
};
std::vector<CurveProjection> SeparateCurvePorts(std::span<const Contour> curves,
    std::span<const CurveConnection> contacts);

// Rigid translation that unfolds straight approaches facing a fixed
// terminal. This is a placement preference, not a bound on the arc.
Point AlignCurveApproaches(std::span<const Contour> curves,
    std::span<const CurveInsertion> inserts,const FixedSpace& fixed);

// Adjacent proposed seats can request free stations, or carry a
// facing arm along when a sweep reaches it. The physical intervals
// are always mandatory. A proposal does not lock or approve a seat.
struct CurveGap {
    int requested=0;
    bool carry=false;
};

// Project ordered occupied intervals onto a finite guide. Adjacent
// intervals may share a landing station, never an interior station.
// A bend can leave enough stations between two inserts while their
// physical footprints still meet. Compare translated positions, not
// the original targets, as each interval is pinned.
using CurvePairFit=std::function<bool(std::size_t,CurveCut,std::size_t,CurveCut)>;
using CurveSeatTest=std::function<bool(std::size_t,CurveCut)>;
// A usable approach takes priority over retaining its original
// station. Neither preference removes an otherwise legal interval.
struct CurveSeatCost {
    int approach=0,displaced=0;
    auto operator<=>(const CurveSeatCost&) const = default;
    explicit operator bool() const { return approach || displaced; }
    void Include(CurveSeatCost other) { approach+=other.approach; displaced+=other.displaced; }
};
using CurveSeatPreference=std::function<CurveSeatCost(std::size_t,CurveCut)>;
bool TrySeparateCurveIntervals(std::span<CurveCut> intervals,int stations,
    const CurveSeatTest& available={},std::span<const std::size_t> priority={},std::span<const CurveGap> gaps={},
    const CurvePairFit& compatible={},const CurveSeatPreference& touches={});
void SeparateCurveIntervals(std::span<CurveCut> intervals,int stations,
    const std::function<bool(std::size_t,CurveCut)>& available={});
CurveCut LocateFixedCurveCut(const Contour& contour,const std::array<CliffPort,2>& ports);
void ConfirmCurveConnection(const MapDomain& ground,const Contour& contour,const CurveConnection& connection);
void BindCurveConnections(std::span<const Contour> guides,std::span<Contour> contours,std::span<CurveConnection> connections);
// A caller that owns all resulting rings can request a topology
// change. Every insert must still bind to its original arc or a child.
bool BindEditedInsertions(std::size_t original,std::span<const Contour> contours,
    std::span<CurveInsertion> inserts,const FootprintAvoidance& edit,std::string* conflict);
bool ConnectCurveInsertions(HeightField& ground,std::vector<Contour>& contours,std::span<CurveInsertion> inserts,
    int approach,const std::vector<bool>& protectedCells,CurveRegionValues* wet=nullptr,WalkConnectivity* walking=nullptr,
    std::string* conflict=nullptr,const std::set<std::size_t>& freeMapEnds={},FootprintAvoidance* changes=nullptr);
}
