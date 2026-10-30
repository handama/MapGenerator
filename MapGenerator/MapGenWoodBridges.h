#pragma once
#include <utility>

// Verified against both maximal-length examples in the user's map. The
// overlay is the middle lane; the underlying three lanes share one plane.
namespace MapGenWoodBridges
{
    constexpr int OverlayX=237,OverlayY=238,MaxOverlayCells=29;
    inline bool SavesTravel(int before,int crossing) {return before==-1 || (before>=0 && before-crossing>=30);}
    inline bool Overlay(int type) {return type==OverlayX || type==OverlayY;}
    struct Head {int slot,dx,dy,entryX,entryY;};
    constexpr Head Heads[]={{1,1,0,-1,2},{3,-1,0,2,2},{4,0,1,2,-1},{6,0,-1,2,2},
                            {2,1,0,-1,2},{5,0,1,2,-1}};
    inline int CanonicalSlot(int slot) {return slot==2?1:slot==5?4:slot;}
    // Four CABHUT cells per head, measured from the updated teaching map.
    inline std::pair<int,int> HutOffset(const Head& h,int shoulder,int distance) {
        return {h.entryX+(h.dy?shoulder*distance:0),h.entryY+(h.dx?shoulder*distance:0)};
    }
}
