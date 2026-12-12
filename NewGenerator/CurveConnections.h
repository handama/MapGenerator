#pragma once

#include "ContourEdit.h"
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
    bool Uses(int i) const { return end==End::Through || (i==1)==(end==End::Start); }
    bool Through() const { return end==End::Through; }
};

struct FixedSeam {
    RimEdge edge;
    int leftLevel, rightLevel, leftWater, rightWater;
};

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
};

void CaptureJunctionSources(std::span<BoundaryJunction> junctions,std::span<const Contour> relief,
    std::span<const Contour> shores,std::span<const Contour> originalRelief,std::span<const Contour> originalBanks);
void BindJunctions(const MapDomain& domain,std::span<BoundaryJunction> junctions,
    std::span<const Contour> relief,std::span<const Contour> shores);
std::vector<Contour> CutFixedSeams(std::vector<Contour> contours,std::span<const BoundaryJunction> junctions);
struct CurveInsertion {
    CurveConnection connection;
    std::vector<RimEdge> replacement;
    std::vector<Point> reservation;
    std::vector<ClearanceCell> landingClearance;
};

CliffPort PortAtEdge(const RimEdge& edge,bool entering);
RimEdge ApproachEdge(CliffPort port,int distance);
CurveCut LocateFixedCurveCut(const Contour& contour,const std::array<CliffPort,2>& ports);
void ConfirmCurveConnection(const MapDomain& ground,const Contour& contour,const CurveConnection& connection);
void BindCurveConnections(std::span<const Contour> guides,std::span<Contour> contours,std::span<CurveConnection> connections);
bool ConnectCurveInsertions(HeightField& ground,std::span<Contour> contours,std::span<CurveInsertion> inserts,
    int approach,const std::vector<bool>& protectedCells,CurveRegionValues* wet=nullptr,WalkConnectivity* walking=nullptr);
}
