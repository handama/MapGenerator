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
};

struct CurveInsertion {
    CurveConnection connection;
    std::vector<RimEdge> replacement;
    std::vector<Point> reservation;
    std::vector<ClearanceCell> landingClearance;
};

CliffPort PortAtEdge(const RimEdge& edge,bool entering);
RimEdge ApproachEdge(CliffPort port,int distance);
CurveCut LocateFixedCurveCut(const Contour& contour,const std::array<CliffPort,2>& ports);
void ConfirmCurveConnection(const HeightField& ground,const Contour& contour,const CurveConnection& connection,
    std::span<const RimEdge> replacement={});
void BindCurveConnections(std::span<const Contour> guides,std::span<Contour> contours,std::span<CurveConnection> connections);
bool ConnectCurveInsertions(HeightField& ground,std::span<Contour> contours,std::span<CurveInsertion> inserts,
    int approach,const std::vector<bool>& protectedCells,CurveRegionValues* wet=nullptr,WalkConnectivity* walking=nullptr);
}
