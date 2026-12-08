#pragma once
#include <utility>

// Verified against both maximal-length examples in the user's map. The
// overlay is the middle lane; the underlying three lanes share one plane.
namespace MapGenWoodBridges
{
    constexpr int OverlayX=237,OverlayY=238,MaxOverlayCells=29;
    constexpr int DecorativeStubMinimum = 4;
    constexpr int DecorativeGapMinimum = 3, DecorativeGapMaximum = 48;
    constexpr int DecorativeSpanMaximum = 2*MaxOverlayCells + DecorativeGapMaximum;
    inline bool SavesTravel(int before,int crossing) {return before==-1 || (before>=0 && before-crossing>=30);}
    inline bool Overlay(int type) {return type==OverlayX || type==OverlayY;}
    constexpr int HeadWidth = 5;
    constexpr int RoadHalfWidth = 1;
    // Includes the dry and wet shoulder kits as well as the local seam fit.
    constexpr int ShoulderRepairMargin = 9;
    struct Head {int slot,dx,dy,entryX,entryY;};
    constexpr Head Heads[]={{1,1,0,-1,2},{3,-1,0,2,2},{4,0,1,2,-1},{6,0,-1,2,2},
                            {2,1,0,-1,2},{5,0,1,2,-1}};
    inline std::pair<int,int> ApproachCell(const Head& head, int x, int y, int row, int lane)
    {
        return {x+head.entryX-row*head.dx+lane*head.dy, y+head.entryY-row*head.dy+lane*head.dx};
    }
    inline int CanonicalSlot(int slot) {return slot==2?1:slot==5?4:slot;}
    constexpr int BankWallSlot(const Head& head)
    {
        return head.dx < 0 ? 38 : head.dy < 0 ? 26 : head.dx ? 18 : 8;
    }
    constexpr std::pair<int,int> BankWallOffset(const Head& head,int lane)
    {
        return {head.dx < 0 ? 1 : head.dy ? lane : 0,head.dy < 0 ? 1 : head.dx ? lane : 0};
    }
}
