#include "pch.h"
#include "MapGen.h"
#include <algorithm>
#include <fstream>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

void RandomMapGenerator::PlaceWaterCliffs(bool seaOnly)
{
    using MapGenConnections::XY;
    if(!cellSlots_ || !workCells_ || !globalOptions_.cliffDensity || waterCliffsIndex_<0 || waterTileIndex_<0)return;
    const auto* art=TileCellAttrAt(waterCliffsIndex_,0);if(!art || !art->hasFrame)return;
    wchar_t capturePath[32768]={};
    if(GetEnvironmentVariableW(L"RMG_CAPTURE_PRE_WATER",capturePath,static_cast<DWORD>(std::size(capturePath)))>0) {
        std::ofstream out(capturePath,std::ios::binary);
        const auto write=[&](const auto& value){out.write(reinterpret_cast<const char*>(&value),sizeof(value));};
        write(uint32_t(0x57434631));write(uint32_t(sizeof(R250Random)));write(baseLevel_);write(genCode_);write(size_.workSide);write(random25Flag_);write(rng_);
        out.write(reinterpret_cast<const char*>(workCells_),size_.workSide*size_.workSide*sizeof(WorkCell));
        std::vector<MapCell> cells;CellIterator capture;capture.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(const auto* cell=capture.Next())cells.push_back(*cell);
        write(uint32_t(cells.size()));out.write(reinterpret_cast<const char*>(cells.data()),cells.size()*sizeof(MapCell));
        write(uint32_t(decorativeTerrain_.size()));out.write(reinterpret_cast<const char*>(decorativeTerrain_.data()),decorativeTerrain_.size());
        write(uint32_t(riverChannelMask_.size()));out.write(reinterpret_cast<const char*>(riverChannelMask_.data()),riverChannelMask_.size());
        write(uint32_t(terrainObjects_.size()));write(uint32_t(startingPoints_.size()));write(uint32_t(placedBridges_.size()));
        const auto scene=CaptureTerrainConnections();const std::wstring statePath=std::wstring(capturePath)+L".state";std::ofstream state(statePath.c_str());
        state<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
        for(const auto& entry:scene.cells) {
            const auto& c=entry.second;const auto xy=entry.first;const int mark=xy.first+size_.workSide*xy.second;
            state<<xy.first<<' '<<xy.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<' '
                <<(decorativeTerrain_.empty()?0:int(decorativeTerrain_[mark]))<<' '<<c.overlay<<' '<<c.overlayData<<'\n';
        }
        std::printf("WATER-CAPTURE cells=%zu objects=%zu starts=%zu bridges=%zu binary=%d state=%d\n",cells.size(),terrainObjects_.size(),startingPoints_.size(),placedBridges_.size(),out.good()?1:0,state.good()?1:0);
    }
    CellIterator waterScan;waterScan.Reset(cellSlots_,size_.mapWidth,slotStride_);bool hasWater=false;
    while(const auto* c=waterScan.Next())if(IsWaterTile(c)){hasWater=true;break;}
    if(!hasWater)return;
    const int quota=(std::min)(4,1+size_.mapWidth*size_.mapHeight*globalOptions_.cliffDensity/500000);
    const auto started=GetTickCount64();
    // Reserve a useful crossing while both original river banks are still
    // available. Random coast features and islands then respect its real
    // native heads, approaches and locked three-lane clearance.
    int contacts = 0;
    if (!seaOnly) {
        PlanWaterWoodBridgeBanks(true);
        contacts = BuildCoastalCliffs(quota);
    } else if (seaWaterCode_ < 0 || waterSourceCodes_.empty()) {
        return;
    }
    const bool largeIslands=waterAmount_>=55;
    struct Candidate {int x,y,clearance,usable;uint32_t rank;};std::vector<Candidate> candidates;
    std::set<XY> objectBuffer;
    if(largeIslands)for(const auto& object:terrainObjects_)for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)
        objectBuffer.emplace(object.coords.X+xx,object.coords.Y+yy);
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=it.Next()) {
        const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;
        if((x&3) || (y&3) || !IsWaterTile(c) || c->Level+4>kMaxTerrainLevel)continue;
        if (seaOnly && waterSourceCodes_[x + size_.workSide*y] != seaWaterCode_) continue;
        int clearance=0,usable=0;bool usableStillClear=true;
        for(int radius=1;radius<=15;++radius) {
            bool clear=true;
            for(int yy=-radius;yy<=radius && clear;++yy)for(int xx=-radius;xx<=radius;++xx) {
                const auto* n=GetCellAt(x+xx,y+yy);
                if(!n || n->Level!=c->Level || !IsWaterTile(n) || n->SlopeIndex || n->OverlayTypeIndex>=0 || IsHighWoodBridgeClearance(x+xx,y+yy)) {clear=false;break;}
                if(largeIslands && usableStillClear) {
                    const int px=x+xx,py=y+yy,tile=n->IsoTileTypeIndex;
                    const size_t mark=static_cast<size_t>(px+size_.workSide*py);
                    if(IsRampArtCell(n) || (n->AltFlags&AltCellFlags_ContainsBuilding) || IsStartClearArea(px,py)
                        || !IsWithinUsableArea({static_cast<int16_t>(px),static_cast<int16_t>(py)},true)
                        || (mark<decorativeTerrain_.size() && decorativeTerrain_[mark]) || WorkAt(px,py).Byte(71)
                        || objectBuffer.count({px,py}) || tile==waterTileIndex_+6 || tile==waterTileIndex_+7 || tile==waterTileIndex_+13)
                        usableStillClear=false;
                }
            }
            if(!clear)break;clearance=radius;if(usableStillClear)usable=radius;
        }
        if(clearance>=7)candidates.push_back({x,y,clearance,usable,CoordHash(x,y,config_.mapRngSeed^0x57A7E2u)});
    }
    std::sort(candidates.begin(),candidates.end(),[&](const Candidate& a,const Candidate& b){
        return std::make_tuple(largeIslands?-a.usable:0,-a.clearance,a.rank)<std::make_tuple(largeIslands?-b.usable:0,-b.clearance,b.rank);
    });
    int islands=0,attempts=0;std::vector<XY> placed;
    const int islandQuota=largeIslands?(std::min)(2,quota):quota;
    std::vector<Candidate> islandCandidates;
    for(const auto& c:candidates) {
        islandCandidates.push_back(c);
        // A relative shore contour can fail the actual water footprint even
        // at the best centre. Try a few native contours there before moving
        // into narrower water that cannot hold the same ramp and upper area.
        if(largeIslands && c.usable>=10)for(unsigned variant=1;variant<=2;++variant) {
            auto alternative=c;alternative.rank=CoordHash(c.x,c.y,c.rank^(variant*0x9E3779B1u));
            islandCandidates.push_back(alternative);
        }
    }
    for(const auto& c:islandCandidates) {
        // Once a ramp island succeeds, reserve another bounded search for
        // its companion instead of exhausting both quotas on the first.
        const int attemptLimit=largeIslands?(islands>0?24:16):40;
        if(islands>=islandQuota || attempts>=attemptLimit)break;
        bool spaced=true;
        for(const auto p:placed)if(std::abs(p.first-c.x)<(largeIslands?45:24) && std::abs(p.second-c.y)<(largeIslands?45:24))spaced=false;
        if(!spaced)continue;
        if(largeIslands && !placed.empty()) {
            const auto* center=GetCellAt(c.x,c.y);bool clear=center && IsWaterTile(center);
            for(int yy=-7;yy<=7 && clear;++yy)for(int xx=-7;xx<=7;++xx) {
                const auto* n=GetCellAt(c.x+xx,c.y+yy);
                if(!n || !IsWaterTile(n) || n->Level!=center->Level || n->SlopeIndex || n->OverlayTypeIndex>=0
                    || IsHighWoodBridgeClearance(c.x+xx,c.y+yy)){clear=false;break;}
            }
            if(!clear)continue;
        }
        ++attempts;
        if(!largeIslands) {
            if(GrowConnectedMicro(c.x,c.y,3,c.rank,24,false)) {placed.emplace_back(c.x,c.y);++islands;}
            continue;
        }
        struct Saved {MapCell* cell;MapCell value;WorkCell work;};
        std::vector<Saved> saved;
        CellIterator save;save.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while(auto* cell=save.Next()) {
            const int x=cell->MapCoords&0xffff,y=static_cast<uint32_t>(cell->MapCoords)>>16;
            saved.push_back({cell,*cell,WorkAt(x,y)});
        }
        const auto decoration=decorativeTerrain_;
        const int oldIslands=decorativeIslands_;
        const auto beforeIsland=CaptureTerrainConnections();
        const auto attemptStart=GetTickCount64();
        const int shoreArea=120;
        const int upperArea=80;
        const bool shore=GrowConnectedMicro(c.x,c.y,2,c.rank,shoreArea,false);
        const auto shoreEnd=GetTickCount64();
        bool coast=shore && BuildCoastalCliffs(1,c.x,c.y,upperArea,&beforeIsland)>0;
        if(coast) {
            const auto afterIsland=CaptureTerrainConnections();
            coast=MapGenConnections::PreservesHardConstraints(beforeIsland,afterIsland,MapGenConnections::Check(beforeIsland),MapGenConnections::Check(afterIsland))
                && MapGenConnections::PreservesLandAccess(beforeIsland,afterIsland);
        }
        char profile[4]={};if(GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profile,sizeof(profile)))
            std::printf("ISLAND-PROFILE attempt=%d clearance=%d usable=%d shore=%d shore-ms=%llu coast=%d coast-ms=%llu\n",attempts,c.clearance,c.usable,shore?1:0,shoreEnd-attemptStart,coast?1:0,GetTickCount64()-shoreEnd);
        if(coast) {
            // The temporary low shore island is part of a water-cliff feature.
            // Its ordinary-island bits must not suppress the later inland
            // decoration pass or consume that pass's island quota.
            for(const auto& s:saved) {
                const int x=s.value.MapCoords&0xffff,y=static_cast<uint32_t>(s.value.MapCoords)>>16;
                const size_t index=static_cast<size_t>(x+size_.workSide*y);
                const uint8_t old=index<decoration.size()?decoration[index]:0;
                const bool changed=s.cell->IsoTileTypeIndex!=s.value.IsoTileTypeIndex || s.cell->Height!=s.value.Height
                    || s.cell->Level!=s.value.Level || s.cell->SlopeIndex!=s.value.SlopeIndex;
                if(changed || decorativeTerrain_[index]!=old)
                    decorativeTerrain_[index]=static_cast<uint8_t>((decorativeTerrain_[index]&~3u)|(old&3u)|16u);
            }
            decorativeIslands_=oldIslands;
            placed.emplace_back(c.x,c.y);++islands;
        } else {
            for(const auto& s:saved) {
                *s.cell=s.value;
                const int x=s.value.MapCoords&0xffff,y=static_cast<uint32_t>(s.value.MapCoords)>>16;
                WorkAt(x,y)=s.work;
            }
            decorativeTerrain_=decoration;decorativeIslands_=oldIslands;
            connectionRefineValid_[0]=connectionRefineValid_[1]=false;
        }
    }
    if(largeIslands && !islands) {
        int fallbackAttempts=0;
        for(const auto& c:candidates) {
            if(islands>=quota || fallbackAttempts>=40)break;
            bool spaced=true;for(const auto p:placed)
                if(std::abs(p.first-c.x)<24 && std::abs(p.second-c.y)<24)spaced=false;
            if(!spaced)continue;
            ++fallbackAttempts;
            if(GrowConnectedMicro(c.x,c.y,3,c.rank,24,false)) {placed.emplace_back(c.x,c.y);++islands;}
        }
    }
    char profile[4]={};if(GetEnvironmentVariableA("RMG_PROFILE_CONNECTIONS",profile,sizeof(profile)))
        std::printf("WATER-CLIFF-PROFILE ms=%llu contacts=%d islands=%d attempts=%d\n",GetTickCount64()-started,contacts,islands,attempts);
    DiagLog("WATER-CLIFF contacts=%d islands=%d attempts=%d",contacts,islands,attempts);
}
