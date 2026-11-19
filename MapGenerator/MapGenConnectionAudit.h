#pragma once

#include "MapGenConnections.h"
#include "MapGenRoadConnections.h"
#include <map>
#include <memory>
#include <string>
#include <vector>

// No editor or generator state: the same snapshot is used by the generator,
// the command-line checker and transaction preflight. Coordinates are map X/Y.
namespace MapGenConnections
{
    enum class Kind { Ground, Cliff, Shore, Ramp, Waterfall, Water, WoodBridge, WaterCliff, WaterBridge };
    enum class Domain { Cliff, Shore, WaterfallBody };
    struct Port { int x=0,y=0,dir=0,side=1,datum=0; Domain domain=Domain::Cliff; };
    struct Frame { int x=0,y=0,sub=0,z=0,ramp=0,terrain=0; };
    struct Shape {
        int tile=0,slot=0,family=-1,width=0,height=0;
        Kind kind=Kind::Ground;
        std::vector<Frame> frames;
        std::vector<Port> ports;
    };
    struct Cell { int tile=0,sub=0,level=0,ramp=0; bool locked=false,sand=false,waterfallPlane=false; int overlay=-1,overlayData=0; };
    using XY=std::pair<int,int>;
    using SurfaceRamps=std::map<std::pair<int,int>,int>;
    using SurfaceTerrains=std::map<std::pair<int,int>,int>;
    struct Snapshot {
        std::map<XY,Cell> cells;
        std::map<int,Shape> shapes;
        // Ordinary ground vertices with eight-way image ports.
        std::map<int,Shape> roadShapes;
        std::shared_ptr<const SurfaceRamps> surfaceRamps;
        std::shared_ptr<const SurfaceTerrains> surfaceTerrains;
        std::vector<std::vector<XY>> foundations;
        int beachTile=0,baseLevel=0;
    };
    struct Placement { int x=0,y=0,tile=0,datum=0; bool complete=true; };
    std::vector<MapGenRoads::BridgeLanding> RoadBridgeLandings(const Snapshot& scene);
    struct Issue {
        std::string code;
        int x=0,y=0,tile=-1,otherTile=-1,expected=0,actual=0,piece=-1;
        bool hard=true;
    };
    struct Audit {
        std::vector<Placement> pieces;
        std::vector<Issue> issues;
        int ports=0,borderPorts=0,matchedPorts=0;
        int HardErrors() const;
        int Count(const char* code) const;
        std::string Json() const;
    };
    enum class RepairScope { All, Cliffs, Shores };
    struct RepairResult {
        Audit before,after;
        int accepted=0,rejected=0,candidates=0;
        bool budgetExhausted=false;
    };
    // End caps each expose one cliff port and two shore ports at different
    // datums. Body ports enforce 1 + optional/repeated 2/3 + 4 assembly.
    std::vector<Port> PortsFor(Kind kind,int slot,int family=-1);
    // Back faces and filler corners are shared. Visible wet/dry faces need
    // a native transition; a water face cannot meet an ordinary earth ramp.
    int CliffMaterial(const Shape& shape,const Port& port);
    bool CompatibleCliffPorts(const Shape& a,const Port& pa,const Shape& b,const Port& pb);
    Audit Check(const Snapshot& scene);
    // A small flat remnant below native back faces belongs to their low plane.
    // Returns -1 for an open/ambiguous component; optionally returns its cells.
    int EnclosedCliffGroundPlane(const Snapshot& scene,XY at,std::vector<XY>* enclosed=nullptr);
    // Bare flat ground enclosed by water/wet shore frames has no dry island coast.
    // Bounded conservative search leaves shores, ramps, cliffs and edges alone.
    std::vector<std::vector<XY>> UnsupportedWaterGround(const Snapshot& scene);
    int ClearUnsupportedWaterGround(Snapshot& scene,const Audit* known=nullptr);
    std::vector<std::vector<Placement>> UnsupportedShoreIslands(const Snapshot& scene,const Audit& audit);
    int FillUnsupportedShoreIslands(Snapshot& scene,const Audit* known=nullptr);
    // Complete pond rings stranded in the sea, or a land-facing shore branch
    // trapped between back cliffs. Keep legal islands and real ponds intact.
    struct ShoreArtifact {std::vector<Placement> pieces;std::vector<XY> ground;bool water=false;};
    std::vector<ShoreArtifact> MisplacedShoreComponents(const Snapshot& scene,const Audit& audit);
    int RepairMisplacedShoreComponents(Snapshot& scene,const Audit* known=nullptr);
    // Stage land behind fully dry shore frames; preserve reef images and locks.
    int FillShoreLandSides(Snapshot& scene,const Audit* known=nullptr);
    // Restore isolated sand on the wet side; never erase a shore or reef TMP.
    int ClearShoreWaterSides(Snapshot& scene,const Audit* known=nullptr);
    // Every changed structural image must be complete and have no hard issue.
    // A reduction in the total error count does not waive a broken new join.
    bool ClosesChangedImages(const Snapshot& before,const Snapshot& after,const Audit& audit);
    bool PreservesHardConstraints(const Snapshot& before,const Snapshot& after,const Audit& prior,const Audit& next);
    bool OnlyAddsLand(const Snapshot& before,const Snapshot& after);
    // Native rock frames cover flat clear ground one or two diagonal cells behind.
    bool IsCliffBackCovered(const Snapshot& scene,XY at);
    bool PreservesLandAccess(const Snapshot& before,const Snapshot& after);
    // A placement preflight rejects all effective-cell collisions. Only cells
    // owned by explicitly removed complete pieces may be reused.
    bool StageReplacement(const Snapshot& scene,const std::vector<Placement>& removed,
                          const std::vector<Placement>& added,Snapshot& staged);
    // Finite, deterministic transactions. Accept only a strict hard-error
    // decrease, with no increase in any other hard constraint category.
    RepairResult Repair(Snapshot& scene,int candidateBudget=128,int commitBudget=8,RepairScope scope=RepairScope::All);
}
