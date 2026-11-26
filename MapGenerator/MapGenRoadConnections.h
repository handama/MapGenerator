#pragma once
#include <vector>
#include <cstdlib>
#include "MapGenBridgeTiles.h"
#include "MapGenWoodBridges.h"

// Normalised DirtRoads catalogue from ConnectedTileDrawer.ini.
// End-cap ports are measured from the user supplied road-end reference map.
namespace MapGenRoads {
struct Port {int x,y,dir,z;};
struct Art {int tile;std::vector<Port> ports;};
static constexpr int DX[8]={0,1,1,1,0,-1,-1,-1};
static constexpr int DY[8]={-1,-1,0,1,1,1,0,-1};
struct BridgeLanding {
    int x,y,z,dir; // Centre of the three dry apron cells; direction outwards.
    bool direct=true;
    bool paved=false;
    std::pair<int,int> ApronCell(int lane) const {
        return {x+(DY[dir]?lane:0),y+(DX[dir]?lane:0)};
    }
    bool Contains(int xx,int yy,int level) const {
        return direct && level==z && (DX[dir]?xx==x && std::abs(yy-y)<=1:yy==y && std::abs(xx-x)<=1);
    }
    Port RoadPort(int lane) const {
        return {x+(DY[dir]?lane-1:0),y+(DX[dir]?lane:0),(dir+4)%8,z};
    }
    bool Matches(int xx,int yy,int direction,int level) const {
        if(!direct)return false;
        for(int lane=0;lane<2;++lane){const auto p=RoadPort(lane);if(p.x==xx && p.y==yy && p.dir==direction && p.z==level)return true;}
        return false;
    }
};
inline BridgeLanding LowBridgeLanding(int x,int y,int z,int overlay) {
    const int slot=MapGenBridgeTiles::LowEnd(overlay);
    const int dir=slot==94?6:slot==92?2:slot==96?0:4;
    return {x+DX[dir],y+DY[dir],z,dir,true,MapGenBridgeTiles::PavedLow(overlay)};
}
inline BridgeLanding HighBridgeLanding(int x, int y, int datum,
                                        const MapGenWoodBridges::Head& head, bool paved = false) {
    const int dir = head.dx == 1 ? 6 : head.dx == -1 ? 2 : head.dy == 1 ? 0 : 4;
    const auto at = MapGenWoodBridges::ApproachCell(head,x,y,0,0);
    return {at.first,at.second,datum+4,dir,true,paved};
}
inline std::vector<Art> Catalogue(int curves,int straight,int slopes,int junctions=-1) {
    std::vector<Art> out;
    const auto add=[&](int base,int slot,std::initializer_list<Port> ports){if(base>=0)out.push_back({base+slot,ports});};
    add(curves,0,{{0,0,0,0},{2,0,1,0}});
    add(curves,1,{{0,0,0,0},{1,1,2,0}});
    add(curves,2,{{0,0,0,0},{1,1,3,0}});
    add(curves,3,{{0,0,0,0},{1,0,5,0}});
    add(curves,4,{{0,0,0,0},{0,1,6,0}});
    add(curves,5,{{1,1,7,0},{1,0,0,0}});
    add(curves,6,{{1,0,1,0},{1,2,2,0}});
    add(curves,7,{{1,0,1,0},{1,1,3,0}});
    add(curves,8,{{0,1,4,0},{1,0,1,0}});
    add(curves,9,{{0,1,6,0},{1,0,1,0}});
    add(curves,10,{{1,1,7,0},{2,0,1,0}});
    add(curves,11,{{0,0,0,0},{2,0,1,0}});
    add(curves,12,{{1,1,2,0},{1,2,3,0}});
    add(curves,13,{{0,1,4,0},{1,1,2,0}});
    add(curves,14,{{1,0,5,0},{1,1,2,0}});
    add(curves,15,{{1,1,7,0},{1,1,2,0}});
    add(curves,16,{{0,1,4,0},{2,1,3,0}});
    add(curves,17,{{1,0,5,0},{1,1,3,0}});
    add(curves,18,{{0,1,6,0},{1,1,3,0}});
    add(curves,19,{{1,0,5,0},{1,1,4,0}});
    add(curves,20,{{0,1,6,0},{0,1,4,0}});
    add(curves,21,{{1,1,7,0},{0,1,4,0}});
    add(curves,22,{{1,1,7,0},{1,1,5,0}});
    add(curves,23,{{1,1,7,0},{0,2,6,0}});
    add(straight,0,{{1,2,5,0},{3,0,1,0}});
    add(straight,1,{{1,2,5,0},{3,0,1,0}});
    add(straight,2,{{1,2,5,0},{3,0,1,0}});
    add(straight,3,{{1,2,5,0},{3,0,1,0}});
    add(straight,4,{{1,1,5,0},{2,0,1,0}});
    add(straight,5,{{1,0,5,0},{1,0,1,0}});
    add(straight,6,{{1,0,5,0},{1,0,1,0}});
    add(straight,13,{{1,1,5,0},{4,0,1,0}});
    add(straight,14,{{1,3,5,0},{2,0,1,0}});
    add(straight,16,{{0,1,6,0},{3,1,2,0}});
    add(straight,17,{{0,1,6,0},{3,1,2,0}});
    add(straight,18,{{0,1,6,0},{3,1,2,0}});
    add(straight,19,{{0,1,6,0},{3,1,2,0}});
    add(straight,20,{{0,1,6,0},{2,1,2,0}});
    add(straight,21,{{0,1,6,0},{1,1,2,0}});
    add(straight,22,{{0,1,6,0},{0,1,2,0}});
    add(straight,23,{{0,1,6,0},{0,1,2,0}});
    add(straight,30,{{0,1,6,0},{3,2,2,0}});
    add(straight,31,{{0,2,6,0},{3,1,2,0}});
    add(straight,33,{{1,1,7,0},{3,3,3,0}});
    add(straight,34,{{1,1,7,0},{3,3,3,0}});
    add(straight,35,{{1,1,7,0},{3,3,3,0}});
    add(straight,36,{{1,1,7,0},{3,3,3,0}});
    add(straight,37,{{1,1,7,0},{2,2,3,0}});
    add(straight,38,{{1,1,7,0},{1,1,3,0}});
    add(straight,39,{{1,1,7,0},{1,1,3,0}});
    add(straight,46,{{1,1,7,0},{4,2,3,0}});
    add(straight,47,{{1,1,7,0},{2,4,3,0}});
    add(straight,49,{{0,0,0,0},{0,3,4,0}});
    add(straight,50,{{0,0,0,0},{0,3,4,0}});
    add(straight,51,{{0,0,0,0},{0,3,4,0}});
    add(straight,52,{{0,0,0,0},{0,3,4,0}});
    add(straight,53,{{0,0,0,0},{0,2,4,0}});
    add(straight,54,{{0,0,0,0},{0,1,4,0}});
    add(straight,55,{{0,0,0,0},{0,0,4,0}});
    add(straight,56,{{0,0,0,0},{0,0,4,0}});
    add(straight,63,{{1,0,0,0},{0,3,4,0}});
    add(straight,64,{{0,0,0,0},{1,3,4,0}});
    add(slopes,0,{{0,1,6,0},{0,1,2,1}});
    add(slopes,1,{{0,1,6,0},{0,1,2,1}});
    add(slopes,2,{{0,0,0,0},{0,0,4,1}});
    add(slopes,3,{{0,0,0,0},{0,0,4,1}});
    add(slopes,4,{{0,1,6,1},{0,1,2,0}});
    add(slopes,5,{{0,1,6,1},{0,1,2,0}});
    add(slopes,6,{{0,0,0,1},{0,0,4,0}});
    add(slopes,7,{{0,0,0,1},{0,0,4,0}});
    add(straight,7,{{1,2,5,0}});
    add(straight,8,{{1,1,5,0}});
    add(straight,9,{{1,1,5,0}});
    add(straight,10,{{3,0,1,0}});
    add(straight,11,{{2,0,1,0}});
    add(straight,12,{{2,0,1,0}});
    add(straight,24,{{0,1,6,0}});
    add(straight,25,{{0,1,6,0}});
    add(straight,26,{{0,2,6,0}});
    add(straight,27,{{2,1,2,0}});
    add(straight,28,{{1,1,2,0}});
    add(straight,29,{{1,1,2,0}});
    add(straight,40,{{1,1,7,0}});
    add(straight,41,{{1,1,7,0}});
    add(straight,42,{{1,1,7,0}});
    add(straight,43,{{3,3,3,0}});
    add(straight,44,{{1,2,3,0}});
    add(straight,45,{{2,2,3,0}});
    add(straight,57,{{0,3,4,0}});
    add(straight,58,{{0,2,4,0}});
    add(straight,59,{{0,2,4,0}});
    add(straight,60,{{0,0,0,0}});
    add(straight,61,{{0,0,0,0}});
    add(straight,62,{{0,0,0,0}});
    // Measured from all eleven junction examples in the user's teaching map.
    add(junctions,0,{{0,0,0,0},{0,1,4,0},{1,1,2,0}});
    add(junctions,1,{{0,1,4,0},{0,1,6,0},{1,1,2,0}});
    add(junctions,2,{{0,0,0,0},{0,1,4,0},{0,1,6,0}});
    add(junctions,3,{{0,0,0,0},{0,1,6,0},{1,1,2,0}});
    add(junctions,4,{{0,0,0,0},{0,1,4,0},{0,1,6,0},{1,1,2,0}});
    add(junctions,5,{{1,1,5,0},{2,0,1,0},{2,2,3,0}});
    add(junctions,6,{{1,1,5,0},{1,1,7,0},{2,2,3,0}});
    add(junctions,7,{{1,1,5,0},{1,1,7,0},{2,0,1,0}});
    add(junctions,8,{{1,1,7,0},{2,0,1,0},{2,2,3,0}});
    add(junctions,9,{{1,1,5,0},{1,1,7,0},{2,0,1,0},{2,2,3,0}});
    add(junctions,10,{{0,3,6,0},{3,0,1,0},{3,3,2,0}});
    return out;
}

// The two-cell transverse strips have identical effective footprints to the
// native cardinal road slopes. A shared-vertex solve may bend these strips;
// every other road image remains a rigid flat surface.
inline int FlexibleAxis(int tile,int straight) {
    if(straight<0)return -1;
    const int slot=tile-straight;
    return slot==22 || slot==23 ? 0 : slot==55 || slot==56 ? 1 : -1;
}
inline int FlexibleTile(int original,int slope,int slopes) {
    if(!slope)return original;
    return slopes<0 ? -1 : slope==1?slopes:slope==3?slopes+4:slope==2?slopes+2:slope==4?slopes+6:-1;
}
}
