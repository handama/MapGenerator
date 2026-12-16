#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace MapGenHills
{
    static constexpr int Corners[19][4]={
        {0,0,0,0},{0,1,1,0},{0,0,1,1},{1,0,0,1},{1,1,0,0},
        {0,0,1,0},{0,0,0,1},{1,0,0,0},{0,1,0,0},{0,1,1,1},
        {1,0,1,1},{1,1,0,1},{1,1,1,0},{0,1,2,1},{1,0,1,2},
        {2,1,0,1},{1,2,1,0},{0,1,0,1},{1,0,1,0}};
    static constexpr int X[4]={0,1,1,0},Y[4]={0,0,1,1};

    constexpr bool CanBeCoveredByCliff(int terrain)
    {
        return terrain == 0 || terrain == 13;
    }

    constexpr bool IsCliffBack(int terrain)
    {
        return terrain == 7 || terrain == 8 || terrain == 15;
    }

    template<class TerrainAbove>
    bool HasCliffBackAbove(int x, int y, int level, const TerrainAbove& terrainAbove)
    {
        // Rock four levels higher can cover ground behind it in the same
        // screen column. Live cells and the packed-map audit share these
        // offsets even though they read TMP metadata differently.
        for (int offset : {1,2}) {
            const int terrain = terrainAbove(x+offset,y+offset,level+4);
            if (IsCliffBack(terrain)) return true;
        }
        return false;
    }

    inline int Pattern(const int* heights)
    {
        const int low=(std::min)({heights[0],heights[1],heights[2],heights[3]});
        for(int slope=0;slope<19;++slope) {
            bool same=true;for(int k=0;k<4;++k)same&=heights[k]-low==Corners[slope][k];
            if(same)return slope;
        }
        return -1;
    }

    inline uint32_t Hash(int x,int y,uint32_t seed)
    {
        uint32_t h=static_cast<uint32_t>(x)*0x9E3779B9u^static_cast<uint32_t>(y)*0x85EBCA6Bu^seed;
        h^=h>>16;h*=0x7FEB352Du;h^=h>>15;h*=0x846CA68Bu;return h^(h>>16);
    }

    inline double Noise(double x,double y,uint32_t seed)
    {
        const int ix=static_cast<int>(std::floor(x)),iy=static_cast<int>(std::floor(y));
        const double u=x-ix,v=y-iy;
        const auto fade=[](double t){return t*t*t*(t*(t*6-15)+10);};
        const auto gradient=[&](int a,int b,double dx,double dy) {
            static constexpr double g[16][2]={
                {1,0},{.9238795,.3826834},{.7071068,.7071068},{.3826834,.9238795},
                {0,1},{-.3826834,.9238795},{-.7071068,.7071068},{-.9238795,.3826834},
                {-1,0},{-.9238795,-.3826834},{-.7071068,-.7071068},{-.3826834,-.9238795},
                {0,-1},{.3826834,-.9238795},{.7071068,-.7071068},{.9238795,-.3826834}};
            const auto& p=g[Hash(a,b,seed)&15];return p[0]*dx+p[1]*dy;
        };
        const double a=gradient(ix,iy,u,v),b=gradient(ix+1,iy,u-1,v);
        const double c=gradient(ix,iy+1,u,v-1),d=gradient(ix+1,iy+1,u-1,v-1);
        const double fx=fade(u),fy=fade(v);
        return (a+(b-a)*fx)*(1-fy)+(c+(d-c)*fx)*fy;
    }
}
