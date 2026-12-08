#pragma once

#include <array>
#include <utility>

namespace MapGenConnections
{
    struct MicroCliffEnd { int x,y,dir,side; };
    struct MicroCliffLink { MicroCliffEnd ends[2]; };
    inline int CliffLowSide(MicroCliffEnd end)
    {
        return end.dir%2 ? (end.side == 1 ? 2 : 0) : (end.side == 1 ? 1 : 3);
    }
    struct CliffRimAttachment {
        MicroCliffEnd port;
        std::pair<int,int> corner;
        int outward;
    };
    // CliffSet connection points from ConnectedTileDrawer.ini. Coordinates
    // are in generator order (the editor transposes both coordinates).
    inline MicroCliffLink MicroCliffLinks(int slot)
    {
        using E=MicroCliffEnd;
        if(slot<1 || slot>40)return {{E{-1,-1,-1,0},E{-1,-1,-1,0}}};
        if(slot==1)return {{E{0,0,0,2},E{1,1,1,1}}};
        if(slot==2)return {{E{0,0,0,2},E{0,0,1,1}}};
        if(slot<=4)return {{E{0,0,3,1},E{1,1,1,1}}};
        if(slot<=7)return {{E{0,0,3,1},E{1,0,1,1}}};
        if(slot==8)return {{E{0,0,1,1},E{0,0,3,1}}};
        if(slot<=11)return {{E{0,1,3,1},E{1,0,0,1}}};
        if(slot<=14)return {{E{0,0,0,1},E{0,0,3,1}}};
        if(slot<=17)return {{E{0,0,0,1},E{0,1,2,1}}};
        if(slot==18)return {{E{0,0,0,1},E{0,0,2,1}}};
        if(slot<=20)return {{E{0,0,0,1},E{1,1,2,1}}};
        if(slot==21)return {{E{0,0,3,2},E{1,1,2,1}}};
        if(slot==22)return {{E{0,0,2,1},E{0,0,3,2}}};
        if(slot<=25)return {{E{0,0,3,2},E{1,0,1,2}}};
        if(slot==26)return {{E{0,0,1,2},E{0,0,3,2}}};
        if(slot<=28)return {{E{0,1,2,2},E{1,0,1,2}}};
        if(slot<=30)return {{E{0,0,1,2},E{0,0,2,2}}};
        if(slot<=32)return {{E{0,1,3,2},E{1,0,0,2}}};
        if(slot==33)return {{E{0,0,0,2},E{0,0,3,2}}};
        if(slot==34)return {{E{0,0,1,1},E{0,0,2,1}}};
        if(slot<=37)return {{E{0,0,0,2},E{0,1,2,2}}};
        if(slot==38)return {{E{0,0,0,2},E{0,0,2,2}}};
        if(slot==39)return {{E{0,0,2,2},E{0,0,3,1}}};
        return {{E{0,0,0,1},E{0,0,1,2}}};
    }
    // Approved A-H catalogue: every cliff terminal is on an upper (+4) frame.
    // Split ends belong to R7/R10, not to the lower frame of R6/R9.
    inline MicroCliffEnd MicroRampEnd(int slot)
    {
        switch(slot) {
        case 1:return {0,1,3,1};case 2:return {2,1,1,1};
        case 3:return {1,2,2,1};case 4:return {1,0,0,1};
        case 5:return {0,2,3,2};case 7:return {1,0,1,2};
        case 8:return {2,0,0,2};case 10:return {0,1,2,2};
        default:return {-1,-1,-1,0};
        }
    }

    // Spaces marked in the editor's ramp-approach example. The nearest
    // two rows span five cells; the third narrows to three.
    inline std::array<std::pair<int,int>,13> CliffRampApproachArea(int x, int y, int direction)
    {
        constexpr int dx[]{0,1,0,-1}, dy[]{-1,0,1,0};
        std::array<std::pair<int,int>,13> cells{};
        int index = 0;
        for (int row = 1; row <= 3; ++row) {
            const int halfWidth = row < 3 ? 2 : 1;
            for (int lane = -halfWidth; lane <= halfWidth; ++lane)
                cells[index++] = {x+row*dx[direction]-lane*dy[direction],y+row*dy[direction]+lane*dx[direction]};
        }
        return cells;
    }

    // The two halves have the same datum and exclusive effective TMP frames.
    struct RampMateOffset { int x,y,slot; };
    inline RampMateOffset RampMate(int slot)
    {
        switch(slot) {
        case 6:return {1,2,7};case 7:return {-1,-2,6};
        case 9:return {2,1,10};case 10:return {-2,-1,9};
        default:return {0,0,0};
        }
    }

    inline MicroCliffEnd WaterfallCliffEnd(int family,int slot)
    {
        if(family<0 || family>3 || (slot!=1 && slot!=4))return {-1,-1,-1,0};
        const bool horizontal=family>=2,front=family==0 || family==2;
        const bool start=horizontal?slot==1:slot==4;
        const int normal=front?1:0;
        return {horizontal?(start?0:1):normal,horizontal?normal:(start?0:1),
                horizontal?(start?3:1):(start?0:2),front?1:2};
    }
    inline MicroCliffLink MicroShoreLinks(int slot)
    {
        using E=MicroCliffEnd;
        if(slot<1 || slot>42)return {{E{-1,-1,-1,0},E{-1,-1,-1,0}}};
        if(slot<=3)return {{E{0,0,3,1},E{1,0,1,1}}};
        if(slot==4)return {{E{0,0,3,1},E{0,0,1,1}}};
        if(slot==5)return {{E{0,0,3,1},E{1,1,1,1}}};
        if(slot==6)return {{E{0,1,3,1},E{1,0,1,1}}};
        if(slot<=8)return {{E{0,0,3,1},E{0,0,0,1}}};
        if(slot<=11)return {{E{0,0,0,1},E{0,1,2,1}}};
        if(slot==12)return {{E{0,0,0,1},E{0,0,2,1}}};
        if(slot==13)return {{E{1,0,0,1},E{0,1,2,1}}};
        if(slot==14)return {{E{0,0,0,1},E{1,1,2,1}}};
        if(slot<=16)return {{E{0,1,2,1},E{0,1,3,2}}};
        if(slot<=19)return {{E{0,1,3,2},E{1,1,1,2}}};
        if(slot==20)return {{E{0,1,3,2},E{0,1,1,2}}};
        if(slot==21)return {{E{0,2,3,2},E{1,1,1,2}}};
        if(slot==22)return {{E{0,1,3,2},E{1,2,1,2}}};
        if(slot<=24)return {{E{1,1,1,2},E{1,1,2,2}}};
        if(slot<=27)return {{E{1,0,0,2},E{1,1,2,2}}};
        if(slot==28)return {{E{1,0,0,2},E{1,0,2,2}}};
        if(slot==29)return {{E{1,0,0,2},E{2,1,2,2}}};
        if(slot==30)return {{E{2,0,0,2},E{1,1,2,2}}};
        if(slot<=32)return {{E{1,0,0,2},E{1,0,1,1}}};
        if(slot<=34)return {{E{0,1,2,1},E{1,0,1,1}}};
        if(slot<=36)return {{E{0,0,0,1},E{1,1,1,2}}};
        if(slot<=38)return {{E{0,1,3,2},E{1,0,0,2}}};
        if(slot==41)return {{E{0,3,2,1},E{4,1,0,1}}};
        if(slot==42)return {{E{1,4,2,1},E{7,2,0,1}}};
        return {{E{0,0,3,1},E{1,1,2,2}}};
    }
}
