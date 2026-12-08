#include "pch.h"
#include "MapGen.h"
#include "MapGenHighwayGeometry.h"
#include "MapGenHillSurface.h"
#include "MapGenRoadConnections.h"
#include <array>
#include <cstring>
#include <fstream>
#include <numeric>
#include <queue>
#include <set>

namespace
{
    using XY=std::pair<int,int>;
    constexpr int DX[4]={1,0,-1,0},DY[4]={0,1,0,-1};
    constexpr int EdgeA[4][2]={{1,2},{3,2},{0,3},{0,1}};
    constexpr int EdgeB[4][2]={{0,3},{0,1},{1,2},{3,2}};
}

void RandomMapGenerator::PrepareOrganicBuildingFlats()
{
    if(!cellSlots_ || !workCells_)return;
    const int side=size_.workSide;
    hillFlatLevels_.assign(static_cast<size_t>(side)*side,-1);
    std::set<XY> claimed;
    std::vector<std::vector<XY>> foundations;
    for(const auto& building:structures_) {
        if (building.purpose == MapStructurePurpose::BridgeRepair) {
            // Keep the existing wheel surface instead of extending a flat pad.
            claimed.emplace(building.coords.X, building.coords.Y);
            continue;
        }
        int width=1,height=1;
        for(const auto& type:neutralTechBuildings_)if(building.typeName && !std::strcmp(type.name,building.typeName)) {
            width=type.width;height=type.height;break;
        }
        std::vector<XY> footprint;
        for(int y=0;y<height;++y)for(int x=0;x<width;++x) {
            const XY at{building.coords.X+x,building.coords.Y+y};const auto* c=GetCellAt(at.first,at.second);
            if(c && (c->AltFlags&AltCellFlags_ContainsBuilding)){footprint.push_back(at);claimed.insert(at);}
        }
        if(!footprint.empty())foundations.push_back(std::move(footprint));
    }
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=it.Next()) {
        const XY at{static_cast<int16_t>(c->MapCoords&0xffff),static_cast<int>(static_cast<uint32_t>(c->MapCoords)>>16)};
        if(!(c->AltFlags&AltCellFlags_ContainsBuilding) || !claimed.insert(at).second)continue;
        std::vector<XY> group{at};
        for(size_t q=0;q<group.size();++q)for(int d=0;d<4;++d) {
            const XY next{group[q].first+DX[d],group[q].second+DY[d]};const auto* n=GetCellAt(next.first,next.second);
            if(n && (n->AltFlags&AltCellFlags_ContainsBuilding) && claimed.insert(next).second)group.push_back(next);
        }
        foundations.push_back(std::move(group));
    }
    const uint32_t salt=MapGenHills::Hash(config_.mapRngSeed,globalOptions_.seed04C,0xB017D1A5u);
    for(const auto& footprint:foundations) {
        const int level=GetCellAt(footprint.front().first,footprint.front().second)->Level;
        const uint32_t seed=MapGenHills::Hash(footprint.front().first,footprint.front().second,salt);
        const int reach=static_cast<int>((seed>>4)%6),budget=static_cast<int>(footprint.size())+(reach*reach+reach)*2;
        std::set<XY> selected(footprint.begin(),footprint.end()),queued=selected;
        struct Candidate {uint32_t rank;XY at;bool operator<(const Candidate& b)const{return rank>b.rank;}};
        std::priority_queue<Candidate> pending;
        const auto offer=[&](XY at) {
            if(!queued.insert(at).second)return;
            const auto* c=GetCellAt(at.first,at.second);if(!c || c->Level!=level || c->SlopeIndex || IsWaterTile(c) || IsShoreTile(c)
                || IsCliffFamilyTile(c) || IsRampArtCell(c) || (c->AltFlags&AltCellFlags_ContainsBuilding))return;
            int distance=100;for(const auto& p:footprint)distance=(std::min)(distance,(std::max)(std::abs(p.first-at.first),std::abs(p.second-at.second)));
            if(distance>reach)return;
            const double noise=MapGenHills::Noise(at.first*.28,at.second*.28,seed);
            pending.push({static_cast<uint32_t>((distance+1+noise)*1000000)+MapGenHills::Hash(at.first,at.second,seed)%1300000u,at});
        };
        for(const auto& p:footprint)for(int d=0;d<4;++d)offer({p.first+DX[d],p.second+DY[d]});
        while(!pending.empty() && static_cast<int>(selected.size())<budget) {
            const auto p=pending.top().at;pending.pop();selected.insert(p);
            for(int d=0;d<4;++d)offer({p.first+DX[d],p.second+DY[d]});
        }
        for(const auto& p:selected) {
            hillFlatLevels_[p.first+side*p.second]=static_cast<int8_t>(level);
            WorkAt(p.first,p.second).Byte(69)=1;
        }
    }
}

void RandomMapGenerator::ReserveOrganicReliefDatum()
{
    if(!cellSlots_ || config_.slopeDensity<=0 || baseLevel_>=2)return;
    int highest=0;
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=it.Next()) {
        const auto* frame=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        const int slope=frame && frame->hasFrame?frame->rampType:c->SlopeIndex;
        int top=c->Level;
        if(slope>=0 && slope<19)for(int corner:MapGenHills::Corners[slope])top=(std::max)(top,c->Level+corner);
        highest=(std::max)(highest,top);
    }
    // Cliff generation has already used all requested terraces. Only its real
    // remaining headroom can now lift the common datum and admit lowland hollows.
    // Moving water and every structural surface together preserves their joins.
    const int shift=(std::min)(2-baseLevel_,kMaxTerrainLevel-highest);
    if(shift<=0)return;
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(auto* c=it.Next()) {
        c->Level+=shift;
        const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;
        const size_t index=static_cast<size_t>(x+size_.workSide*y);
        if(index<levelAndPassability_.size())levelAndPassability_[index].cellLevel=static_cast<uint8_t>(c->Level);
    }
    baseLevel_+=shift;
    for(auto* region:regions_)if(region)region->level+=shift;
    for(auto& ramp:placedRamps_)ramp.level+=shift;
    for(auto& transaction:rampTransactions_) {
        transaction.level+=shift;
        for(auto& old:transaction.before)old.cell.Level+=shift;
    }
    for(auto& old:beforeCliffs_)old.cell.Level+=shift;
    for(auto& level:cliffGroundLevels_)if(level>=0)level+=shift;
    for(auto& level:hillFlatLevels_)if(level>=0)level=static_cast<int8_t>(level+shift);
    ShiftWaterLandformDatums(shift);
    for(auto& entry:elevGrid_)entry.corner+=15*shift;
    connectionRefineValid_[0]=connectionRefineValid_[1]=false;
    DiagLog("HILL-DATUM shift=%d base=%d structural-top=%d",shift,baseLevel_,highest+shift);
}

void RandomMapGenerator::GenerateOrganicHills(bool microOnly)
{
    using namespace MapGenHills;
    if(config_.slopeDensity==0)return;
    if(microOnly && std::none_of(decorativeTerrain_.begin(),decorativeTerrain_.end(),[](uint8_t d){return (d&3)==1 && !(d&0x40);}))return;
    if(!cellSlots_ || !workCells_ || rampBaseIndex_<0)return;
    bool available[19]={true};
    for(int s=1;s<19;++s) {
        const auto* a=TileCellAttrAt(rampBaseIndex_+s-1,0);
        available[s]=a && a->hasFrame && a->rampType==s;
    }
    if(!available[1] || !available[2] || !available[3] || !available[4])return;
    if(!microOnly)ReserveOrganicReliefDatum();
    const int side=size_.workSide,area=side*side;
    if(!microOnly)PrepareOrganicBuildingFlats();
    // Old frozen inputs predate the separate start mask. Reconstruct their
    // existing protected flood from its marks, not from a new rectangle.
    if(startHillFlats_.empty() && startAreaMask_.empty() && !startingPoints_.empty()) {
        startHillFlats_.assign(area,0);
        for(const auto& start:startingPoints_) {
            struct Point {int distance,x,y;bool operator<(const Point& b)const{return distance>b.distance;}};
            std::priority_queue<Point> pending;std::set<XY> seen;
            pending.push({0,start.coords.X,start.coords.Y});seen.emplace(start.coords.X,start.coords.Y);int marked=0;
            while(!pending.empty() && marked<400) {
                const auto p=pending.top();pending.pop();const auto* c=GetCellAt(p.x,p.y);
                if(!c || !WorkAt(p.x,p.y).Byte(69))continue;
                startHillFlats_[p.x+side*p.y]=1;++marked;
                for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                    const int x=p.x+xx,y=p.y+yy;if(!GetCellAt(x,y) || !seen.emplace(x,y).second)continue;
                    pending.push({(x-start.coords.X)*(x-start.coords.X)+(y-start.coords.Y)*(y-start.coords.Y),x,y});
                }
            }
        }
    }
    std::vector<uint8_t> beach(area,0),cliffFlats(area,0),bridgeFlats(area,0);
    auto coastAndBridges = CaptureTerrainConnections();
    // The hill solver also visits ordinary slopes. Fix the real crossing
    // between each pair of cliff wings so a solved stagger or bend remains
    // part of the finished cliff. Surrounding free ground can still grade.
    for (const auto [x,y] : MapGenConnections::NativeRampTreadCells(coastAndBridges))
        cliffFlats[x+side*y]=1;
    // A wide or corner wet exit contains ordinary slope art between its
    // native flanks. The ordinary solver must keep those exact tread frames
    // as well as the visibly structural flanks. Match the committed edit
    // against the live tile so an earlier legal refit never pins stale art.
    for (const auto& contact : plateauWaterContacts_)
        for (const auto& edit : contact.edits) {
            const auto& tread=edit.result;
            if (!tread.ramp || tread.tile!=rampBaseIndex_+tread.ramp-1) continue;
            const auto at=coastAndBridges.cells.find(edit.at);
            if (at==coastAndBridges.cells.end()) continue;
            const auto& cell=at->second;
            if (std::tie(cell.tile,cell.sub,cell.level,cell.ramp)==std::tie(tread.tile,tread.sub,tread.level,tread.ramp))
                cliffFlats[edit.at.first+side*edit.at.second]=1;
        }
    std::set<XY> crestRoutes;
    if (!primaryIslandRelief_.empty()) {
        std::set<int> surveyed;
        for (const auto& start : startingPoints_) {
            const int island = SourceIslandAt({start.coords.X, start.coords.Y}, 0);
            if (!island || primaryIslandRelief_[island] == IslandRelief::Flat || !surveyed.insert(island).second) continue;
            MeasurePrimaryIslandRamps(coastAndBridges, island, true, nullptr, &crestRoutes);
        }
    }
    // Pin all three landing lanes. A wooden bridge can leave one unused
    // by its two-cell trail, while a highway uses the whole apron.
    for(const auto& bank:MapGenConnections::RoadBridgeLandings(coastAndBridges))if(bank.direct)for(int lane=-1;lane<=1;++lane) {
        const int x=bank.x+(MapGenRoads::DY[bank.dir]?lane:0),y=bank.y+(MapGenRoads::DX[bank.dir]?lane:0);
        if(GetCellAt(x,y))bridgeFlats[x+side*y]=1;
    }
    std::set<XY> objects;for(const auto& object:terrainObjects_)objects.emplace(object.coords.X,object.coords.Y);
    // The audit can omit flat beach cells hidden below an island cliff.
    // Raising their corners would make them slopes and remove that exemption.
    // Keep the full beach flat even when the renderer hides part of it.
    for (const auto& entry : MapGenConnections::ShoreBeachCells(coastAndBridges,nullptr,nullptr,
        MapGenConnections::ShoreApronUse::PreserveGrade))
        beach[entry.first.first + side * entry.first.second] = 1;
    const auto viewLimits = MapGenConnections::TerrainViewHeightLimits(coastAndBridges);
    CellIterator it;it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(const auto* c=it.Next()) {
        const int slot=c->IsoTileTypeIndex-shoreTileIndex_+1;
        if(slot!=27 && slot!=28 && slot!=31 && slot!=32)continue;
        const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,0);if(!a || a->cellsInX<=0)continue;
        const int off=slot==27 || slot==31?1:0;
        const int x=(c->MapCoords&0xffff)-c->Height%a->cellsInX+off;
        const int y=(static_cast<uint32_t>(c->MapCoords)>>16)-c->Height/a->cellsInX+off;
        // This unoccupied cell belongs to the sparse corner's actual upper
        // or lower plane. It is not a general one-cell cliff exclusion ring.
        if(GetCellAt(x,y))cliffFlats[x+side*y]=1;
    }
    struct Surface {MapCell* cell;int x,y;std::array<int,4> z;bool editable,micro,road,paved;};
    std::vector<Surface> cells;std::vector<int> at(area,-1);
    it.Reset(cellSlots_,size_.mapWidth,slotStride_);
    while(auto* c=it.Next()) {
        const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16,index=x+side*y;
        if(IsWaterTile(c) || (IsCliffFamilyTile(c) && !IsBigRampPiece(c)))continue;
        const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        if(IsBigRampPiece(c) && (!a || !a->hasFrame || a->terrainType==15))continue;
        if(IsShoreTile(c) && (!a || !a->hasFrame || a->terrainType!=14))continue;
        // Non-morphable dry LAT/road cells still constrain their neighbours.
        // Omitting them would create unsupported steps beside unchanged art.
        if(!IsMorphableTile(c->IsoTileTypeIndex) && !IsBigRampPiece(c) && !IsShoreTile(c)
            && (!a || !a->hasFrame || a->terrainType==15))continue;
        const int slope=a && a->hasFrame?a->rampType:c->SlopeIndex;if(slope<0 || slope>=19)continue;
        const uint8_t decor=decorativeTerrain_.empty()?0:decorativeTerrain_[index];
        const bool micro=(decor&3)==1;
        const bool flexiblePavement = pavedRoadSlopesIndex_ >= 0
            && MapGenHighways::InSet(c->IsoTileTypeIndex, pavedRoadsIndex_, 2);
        const bool pavedGrade = MapGenHighways::InSet(c->IsoTileTypeIndex, pavedRoadSlopesIndex_, 4);
        const bool paved = flexiblePavement || pavedGrade;
        const bool road = paved || IsDirtRoadTile(c);
        const bool fixedPavement = pavedGrade || (!paved && (IsPavedRoadTile(c) || IsPavedRoadEndTile(c)));
        // Wheel routes can usually follow a graded surface. The routes to
        // starting cliff exits must stay at crest level all the way there.
        const auto& surface = coastAndBridges.cells.at({x,y});
        const bool locked = surface.locked && !surface.reservedLandRoute;
        const bool fixedStructure = coastAndBridges.terrainReservations
            && coastAndBridges.terrainReservations->Contains({x,y});
        bool editable=((!paved && IsMorphableTile(c->IsoTileTypeIndex)) || (road && !microOnly && !slope)) && !fixedPavement
            && !fixedStructure && !IsBigRampPiece(c) && !IsShoreTile(c) && c->OverlayTypeIndex<0
            && !(c->AltFlags&AltCellFlags_ContainsBuilding) && !objects.count({x,y}) && !IsStartClearArea(x,y)
            && (road || !locked) && !IsWoodBridgeLanding(x,y) && !crestRoutes.count({x,y})
            && !(decor & MapGenConnections::LakeIslandShoreMark)
            && !beach[index] && !cliffFlats[index] && !bridgeFlats[index] && !IsHighWoodBridgeClearance(x,y)
            && (startHillFlats_.empty() || !startHillFlats_[index])
            && (hillFlatLevels_.empty() || hillFlatLevels_[index]<0)
            && (!(decor&3) || micro) && (!microOnly || (micro && !(decor&0x40)));
        // Some native cliff backs rely on the flat diamond they cover.
        // Giving that diamond a slope exposes a low side at the cliff top.
        // The same coverage predicate also leaves visible ground under a
        // high bridge available to the hill solver.
        if (editable && MapGenConnections::IsCliffBackCovered(coastAndBridges,{x,y})) editable=false;
        Surface entry{c,x,y,{},editable,micro,road,paved};
        for(int k=0;k<4;++k)entry.z[k]=c->Level+Corners[slope][k];
        at[index]=static_cast<int>(cells.size());cells.push_back(entry);
    }
    if(std::none_of(cells.begin(),cells.end(),[](const Surface& s){return s.editable;}))return;
    struct RoadImage {int x,y,tile,axis;bool paved;std::vector<int> cells;};
    std::vector<RoadImage> roadImages;std::map<std::tuple<int,int,int>,int> roadKeys;
    std::vector<int> roadAt(cells.size(),-1);
    for(size_t i=0;i<cells.size();++i)if(cells[i].road) {
        const auto* c=cells[i].cell;const auto* a=TileCellAttrAt(c->IsoTileTypeIndex,0);
        if(!a || a->cellsInX<=0){cells[i].editable=false;continue;}
        const int x=cells[i].x-c->Height%a->cellsInX,y=cells[i].y-c->Height/a->cellsInX;
        const auto key=std::make_tuple(x,y,c->IsoTileTypeIndex);auto found=roadKeys.find(key);
        if(found==roadKeys.end()) {
            const bool paved = cells[i].paved;
            int axis = MapGenRoads::FlexibleAxis(c->IsoTileTypeIndex, dirtRoadStraightIndex_);
            if (paved) {
                const int tile = c->IsoTileTypeIndex;
                axis = MapGenHighways::InSet(tile, pavedRoadsIndex_, 2)
                    ? tile - pavedRoadsIndex_ : (tile - pavedRoadSlopesIndex_) % 2;
            } else if (MapGenHighways::InSet(c->IsoTileTypeIndex, dirtRoadSlopesIndex_, 8))
                axis=(c->SlopeIndex==1 || c->SlopeIndex==3)?0:1;
            const int id=static_cast<int>(roadImages.size());roadImages.push_back({x,y,c->IsoTileTypeIndex,axis,paved,{}});found=roadKeys.emplace(key,id).first;
        }
        roadAt[i]=found->second;roadImages[found->second].cells.push_back(static_cast<int>(i));
    }
    for(const auto& image:roadImages) {
        // A straight highway clipped by the map edge uses special allowance
        // in the road audit. Its three-lane slope still needs all its frames.
        bool editable = !image.paved || image.cells.size() == 3;
        for(int i:image.cells)editable&=cells[i].editable;
        // A partly protected image and every existing structural road slope
        // stay fixed as a whole; no partial TMP is ever rewritten.
        if(!editable)for(int i:image.cells)cells[i].editable=false;
    }
    const int count=static_cast<int>(cells.size())*4;
    std::vector<int> parent(count),rank(count,0);std::iota(parent.begin(),parent.end(),0);
    const auto root=[&](int p) {int r=p;while(parent[r]!=r)r=parent[r];while(parent[p]!=p){const int next=parent[p];parent[p]=r;p=next;}return r;};
    const auto join=[&](int a,int b) {a=root(a);b=root(b);if(a==b)return;if(rank[a]<rank[b])std::swap(a,b);parent[b]=a;if(rank[a]==rank[b])++rank[a];};
    for(size_t i=0;i<cells.size();++i)for(int d=0;d<2;++d) {
        const int x=cells[i].x+DX[d],y=cells[i].y+DY[d];if(!GetCellAt(x,y))continue;
        const int other=at[x+side*y];if(other<0)continue;
        // An actual cliff may put independent surfaces at the same coordinate.
        // Only incident cells on a continuous ground surface share vertices.
        for(int k=0;k<2;++k) {
            const int delta=std::abs(cells[i].z[EdgeA[d][k]]-cells[other].z[EdgeB[d][k]]);
            if(delta>=4 || (IsBigRampPiece(cells[i].cell) && IsBigRampPiece(cells[other].cell) && delta))continue;
            join(static_cast<int>(i)*4+EdgeA[d][k],other*4+EdgeB[d][k]);
        }
    }
    std::map<std::tuple<int,int,int,int>,int> roadPorts;
    const auto roadCatalogue=MapGenRoads::Catalogue(dirtRoadCurveIndex_,dirtRoadStraightIndex_,dirtRoadSlopesIndex_,dirtRoadJunctionIndex_);
    for(const auto& image:roadImages) {
        std::map<int,int> sections;
        for(int i:image.cells)for(int k=0;k<4;++k) {
            const int section=image.axis<0?0:image.axis==0?cells[i].x+X[k]:cells[i].y+Y[k];
            const auto result=sections.emplace(section,i*4+k);if(!result.second)join(result.first->second,i*4+k);
        }
        if (image.paved) continue;
        for(const auto& art:roadCatalogue)if(art.tile==image.tile)for(const auto& p:art.ports) {
            const int x=image.x+p.x,y=image.y+p.y;const int i=GetCellAt(x,y)?at[x+side*y]:-1;if(i<0)continue;
            const int k=p.dir==2 || p.dir==4?2:0;
            const auto* f=TileCellAttrAt(cells[i].cell->IsoTileTypeIndex,cells[i].cell->Height);
            const int datum=cells[i].cell->Level-(f?f->heightOffset:0)+p.z;
            roadPorts[{x,y,p.dir,datum}]=i*4+k;
        }
    }
    // Diagonal native road ports may meet only at a corner; the ordinary
    // four-neighbour graph alone does not express that height equality.
    for(const auto& e:roadPorts) {
        const int x=std::get<0>(e.first),y=std::get<1>(e.first),d=std::get<2>(e.first),z=std::get<3>(e.first);
        const auto next=roadPorts.find({x+MapGenRoads::DX[d],y+MapGenRoads::DY[d],(d+4)%8,z});
        if(next!=roadPorts.end())join(e.second,next->second);
    }
    const auto roadTile=[&](int cell,int slope) {
        if(roadAt[cell]<0)return -1;
        const auto& image=roadImages[roadAt[cell]];
        if(!slope)return image.tile;
        if((image.axis==0 && slope!=1 && slope!=3) || (image.axis==1 && slope!=2 && slope!=4) || image.axis<0)return -1;
        if (image.paved) return pavedRoadSlopesIndex_ + slope - 1;
        return MapGenRoads::FlexibleTile(image.tile,slope,dirtRoadSlopesIndex_);
    };
    const auto supported=[&](int cell,int slope) {
        if(slope<0 || slope>=19)return false;
        if(!cells[cell].road)return available[slope];
        const int tile=roadTile(cell,slope);const auto* a=TileCellAttrAt(tile,cells[cell].cell->Height);
        return a && a->hasFrame && a->rampType==slope;
    };
    struct Vertex {int x=0,y=0,original=0,fixed=-1;double target=0;std::vector<int> adjacent;};
    std::vector<Vertex> vertices;std::vector<int> ids(count,-1),mapped(count,-1);
    std::vector<int> conflicts;
    for(size_t i=0;i<cells.size();++i)for(int k=0;k<4;++k) {
        const int r=root(static_cast<int>(i)*4+k);
        if(ids[r]<0){ids[r]=static_cast<int>(vertices.size());vertices.push_back({cells[i].x+X[k],cells[i].y+Y[k],cells[i].z[k],-1,0,{}});}
        const int id=ids[r];mapped[i*4+k]=id;auto& v=vertices[id];
        bool fixed=!cells[i].editable;
        if(cells[i].editable)for(int yy=-1;yy<=0;++yy)for(int xx=-1;xx<=0;++xx) {
            // A rigid road image unifies several different physical corner
            // positions. Test each incident corner, not its representative.
            const auto* n=GetCellAt(cells[i].x+X[k]+xx,cells[i].y+Y[k]+yy);
            if(n) {
                const auto* frame=TileCellAttrAt(n->IsoTileTypeIndex,n->Height);
                // A water diamond contributes no editable ground surface,
                // but still bounds every incident ordinary-ground corner.
                // Keep its original bank vertices instead of raising a free
                // corner over the water beside an intact shared back face.
                if(IsCliffFamilyTile(n) || IsWaterTile(n)
                    || (IsShoreTile(n) && frame && frame->hasFrame && frame->terrainType!=14))fixed=true;
            }
        }
        if(fixed) {
            if(v.fixed>=0 && v.fixed!=cells[i].z[k])conflicts.push_back(id);
            v.fixed=cells[i].z[k];
        }
    }
    for(size_t i=0;i<cells.size();++i)for(int k=0;k<4;++k) {
        const int a=mapped[i*4+k],b=mapped[i*4+(k+1)%4];if(a==b)continue;
        vertices[a].adjacent.push_back(b);vertices[b].adjacent.push_back(a);
    }
    for(auto& v:vertices){auto& a=v.adjacent;std::sort(a.begin(),a.end());a.erase(std::unique(a.begin(),a.end()),a.end());}
    std::vector<int> component(vertices.size(),-1);std::vector<std::vector<int>> components;
    for(size_t v=0;v<vertices.size();++v)if(component[v]<0) {
        const int id=static_cast<int>(components.size());std::vector<int> group{static_cast<int>(v)};component[v]=id;
        for(size_t q=0;q<group.size();++q)for(int next:vertices[group[q]].adjacent)if(component[next]<0){component[next]=id;group.push_back(next);}
        components.push_back(std::move(group));
    }
    std::vector<uint8_t> rejected(components.size(),0);
    for(int v:conflicts)rejected[component[v]]=1;
    const uint32_t seed=Hash(config_.mapRngSeed,globalOptions_.seed04C,0x01A7E5u);
    const double angle=(seed%6283)*.001,cs=std::cos(angle),sn=std::sin(angle);
    const double amount=MapGenControls::Percent(config_.slopeDensity)/100.0;
    // Ordinary relief is centred on the existing ground datum: mostly -2..+2,
    // with occasional larger peaks and hollows. Higher settings chiefly
    // shorten wavelengths; fixed structural surfaces retain their own datum.
    const double reliefSpan=2.0+2.0*amount;
    const int heightBudget=2+static_cast<int>(std::floor(amount*2.0+.5));
    const double detailScale=24/(1+5*amount+.65*std::pow(std::sin(3.141592653589793*amount),4));
    const double groundSpan = std::sqrt(size_.VisibleCellCount() / 2.0);
    const double contourDetail = microOnly ? 0.0 : std::clamp((groundSpan - 96.0) / 60.0, 0.0, 1.0);
    const double bendSpan = std::clamp(1.45 * detailScale, 10.0, 21.0);
    const double edgeSpan = std::clamp(.64 * detailScale, 5.0, 9.0);
    const bool fullHeight=baseLevel_==0 && globalOptions_.cliffDensity>0
        && std::any_of(vertices.begin(),vertices.end(),[](const auto& vertex) {return vertex.original==kMaxTerrainLevel;});
    std::vector<int> reliefMin(vertices.size()),reliefMax(vertices.size());
    std::vector<uint8_t> cornerTreads(vertices.size(),0);
    if (!microOnly && !primaryIslandCornerTreads_.empty())
        for (size_t i = 0; i < cells.size(); ++i)
            if (cells[i].editable && primaryIslandCornerTreads_.count({cells[i].x,cells[i].y}))
                for (int k = 0; k < 4; ++k) cornerTreads[mapped[i*4+k]] = 1;
    std::vector<uint8_t> highwaySections(vertices.size(), 0);
    struct HighwayJoint { int before, seam, after; };
    std::vector<HighwayJoint> highwayJoints;
    std::vector<std::vector<int>> jointsAt(vertices.size());
    for (const auto& image : roadImages) {
        if (!image.paved || image.cells.size() != 3 || !GetCellAt(image.x, image.y)) continue;
        const int first = at[image.x + side * image.y];
        if (first < 0) continue;
        if (cells[first].editable) for (int cell : image.cells)
            for (int corner = 0; corner < 4; ++corner) highwaySections[mapped[cell * 4 + corner]] = 1;

        const bool alongX = image.axis == 0;
        const int x = image.x + alongX, y = image.y + !alongX;
        if (!GetCellAt(x,y)) continue;
        const int next = at[x + side * y];
        if (next < 0 || roadAt[next] < 0) continue;
        const auto& other = roadImages[roadAt[next]];
        if (!other.paved || other.axis != image.axis || other.x != x || other.y != y || other.cells.size() != 3
            || (!cells[first].editable && !cells[next].editable)) continue;

        // Lane boundaries already share vertices. Include fixed native
        // grades here so new relief cannot make a crest at a cliff ramp.
        const int forwardCorner = alongX ? 1 : 3;
        const int seam = mapped[first * 4 + forwardCorner];
        if (seam != mapped[next * 4]) continue;
        const HighwayJoint joint{mapped[first * 4], seam, mapped[next * 4 + forwardCorner]};
        for (int vertex : {joint.before, joint.seam, joint.after})
            jointsAt[vertex].push_back(static_cast<int>(highwayJoints.size()));
        highwayJoints.push_back(joint);
    }
    for(size_t i=0;i<vertices.size();++i) {
        auto& v=vertices[i];
        const double wx=(v.x*cs-v.y*sn)+5*Noise(v.x/31.0,v.y/31.0,seed^0x71A3u);
        const double wy=(v.x*sn+v.y*cs)+5*Noise(v.x/31.0,v.y/31.0,seed^0x52B1u);
        const double broad=Noise(wx/(64-34*amount),wy/(64-34*amount),seed^0xBB31u);
        const double middle=Noise(wx/(38-28*amount),wy/(38-28*amount),seed^0xA57u);
        double edgeX = wx, edgeY = wy;
        if (contourDetail > 0.0) {
            // Bend the slope contours at two fixed cell scales within each
            // hill. The broad relief and the height budget still set its rise.
            const auto displace = [&](uint32_t salt) {
                return contourDetail * (.86 * bendSpan * Noise(wx/bendSpan, wy/bendSpan, salt)
                    + .68 * edgeSpan * Noise(wx/edgeSpan, wy/edgeSpan, salt ^ 0x5C53u));
            };
            edgeX += displace(seed ^ 0x5B879u);
            edgeY += displace(seed ^ 0xA64D3u);
        }
        const double contourMiddle = contourDetail > 0.0
            ? Noise(edgeX/(38-28*amount),edgeY/(38-28*amount),seed^0xA57u) : middle;
        const double detail=Noise(edgeX/detailScale,edgeY/detailScale,seed);
        const double field=(std::max)(-2.0,(std::min)(2.0,5.8*(.40*broad+.30*contourMiddle+.30*detail)));
        const double hotspot=Noise(wx/(18-10*amount),wy/(18-10*amount),seed^0xD31Fu);
        const double rarePeak=amount*amount*(std::abs(hotspot)>.24?(std::min)(2.0,(std::abs(hotspot)-.24)*6.0):0.0);
        reliefMin[i]=(std::max)(0,v.original-heightBudget);
        reliefMax[i]=(std::min)(kMaxTerrainLevel,v.original+heightBudget);
        v.target=v.original+field+(hotspot<0?-rarePeak:rarePeak);
        if (cornerTreads[i]) {
            // A wide corner tread otherwise inherits an almost uniform
            // target from the surrounding hill. Give the flexible part a
            // shorter wave while the same constraints carry the main grade.
            const double local = Noise(wx/5.0,wy/5.0,seed ^ 0x638Du);
            const double offset = v.target-v.original+6.0*amount*local;
            v.target = v.original+(std::max)(-1.0,(std::min)(1.0,offset));
            reliefMin[i] = (std::max)(reliefMin[i],v.original-1);
            reliefMax[i] = (std::min)(reliefMax[i],v.original+1);
        }
        if (highwaySections[i]) {
            // Across a straight row all four lane boundaries are already
            // tied together. Give that section the broad ground profile and
            // one level of relief, with the short waves left to the flanks.
            reliefMin[i] = (std::max)(0, v.original - 1);
            reliefMax[i] = (std::min)(kMaxTerrainLevel, v.original + 1);
            v.target = v.original + (std::max)(-1.0, (std::min)(1.0, (3.2 * broad + 1.8 * middle) * amount));
        }
        // Three cliff steps can use the entire height range. Where the
        // lowest floor stays at zero, turn the lost hollows into hills.
        // The same vertex solver still pins shores, walls and approaches.
        if (!microOnly && baseLevel_ == 0 && v.original == 0)
            v.target = std::abs(v.target);
        // At the top of a three-step landform the unavailable half of the
        // wave becomes a hollow, as the unavailable hollow becomes a hill
        // at level zero. Locked treads and existing low falls stay pinned.
        if (!microOnly && fullHeight && v.original==kMaxTerrainLevel)
            v.target=v.original-std::abs(v.target-v.original);
    }
    std::vector<int> limitedVertices;
    for (const auto& limit : viewLimits) {
        const int cell = at[limit.first.first + side * limit.first.second];
        if (cell < 0 || !cells[cell].editable) continue;
        const auto& corners = cells[cell].z;
        const int lowCorner = static_cast<int>(std::min_element(corners.begin(), corners.end()) - corners.begin());
        const int vertex = mapped[cell * 4 + lowCorner];
        // A cell stores the level of its lowest corner. Capping one such
        // corner keeps the target visible while allowing the others to slope.
        if (reliefMax[vertex] <= limit.second) continue;
        reliefMax[vertex] = limit.second;
        limitedVertices.push_back(vertex);
    }
    std::vector<uint8_t> microVertices(vertices.size(),0);
    for(size_t i=0;i<cells.size();++i)if(cells[i].editable && cells[i].micro)
        for(int k=0;k<4;++k)microVertices[mapped[i*4+k]]=1;
    for(size_t v=0;v<vertices.size();++v)if(microVertices[v] && vertices[v].fixed<0) {
        auto& p=vertices[v];const double direction=p.original>=kMaxTerrainLevel?-1.0:1.0;
        p.target=p.original+direction*(.45+1.5*amount+.8*amount*Noise(p.x/3.0,p.y/3.0,seed^0xC11FFu));
    }
    if (!startingPoints_.empty()) {
        // Use the same connected corners as the hill solver. Fade the
        // target amplitude over the ground surrounding each base, so an
        // irregular starting plot does not show up as a hard slope edge.
        constexpr uint8_t blendReach = 9;
        std::vector<uint8_t> distance(vertices.size(),blendReach);
        std::vector<int> nearby;
        for (size_t i = 0; i < cells.size(); ++i) {
            if (!IsStartClearArea(cells[i].x,cells[i].y)) continue;
            for (int corner = 0; corner < 4; ++corner) {
                const int id = mapped[i*4+corner];
                if (distance[id] == 0) continue;
                distance[id] = 0;
                nearby.push_back(id);
            }
        }
        for (size_t i = 0; i < nearby.size(); ++i) {
            const int id = nearby[i];
            const uint8_t next = distance[id]+1;
            for (const int peer : vertices[id].adjacent) if (next < distance[peer]) {
                distance[peer] = next;
                nearby.push_back(peer);
            }
            auto& vertex = vertices[id];
            if (vertex.fixed >= 0) continue;
            const double width = 3.5 + 3.5*amount + 1.3*Noise(vertex.x/12.0,vertex.y/12.0,seed ^ 0x5A72Fu);
            const double t = (std::min)(1.0,distance[id]/width);
            const double weight = t*t*(3.0-2.0*t);
            vertex.target = vertex.original + (vertex.target-vertex.original)*weight;
        }
    }
    std::vector<int> order(vertices.size());std::iota(order.begin(),order.end(),0);
    std::sort(order.begin(),order.end(),[&](int a,int b){return Hash(vertices[a].x,vertices[a].y,seed^0xED6Eu)<Hash(vertices[b].x,vertices[b].y,seed^0xED6Eu);});
    std::vector<int> low,high;std::vector<uint8_t> queued(vertices.size());
    const auto narrow = [&](int vertex, int minimum, int maximum, std::vector<int>& queue) {
        const int lo = (std::max)(low[vertex], minimum), hi = (std::min)(high[vertex], maximum);
        if (lo > hi) {
            const int part = component[vertex];
            rejected[part] = 1;
            for (int v : components[part]) { low[v] = high[v] = vertices[v].original; queued[v] = 0; }
            return false;
        }
        if (lo != low[vertex] || hi != high[vertex]) {
            low[vertex] = lo;
            high[vertex] = hi;
            if (!queued[vertex]) { queued[vertex] = 1; queue.push_back(vertex); }
        }
        return true;
    };
    const auto propagate=[&](std::vector<int>& queue) {
        for(size_t q=0;q<queue.size();++q) {
            const int a=queue[q];queued[a]=0;if(rejected[component[a]])continue;
            for (int b : vertices[a].adjacent) if (!narrow(b, low[a] - 1, high[a] + 1, queue)) break;
            if (rejected[component[a]]) continue;
            for (int id : jointsAt[a]) {
                const auto& joint = highwayJoints[id];
                // The road seam must stay between the outer edges. If
                // one row rises or falls into it, the next row must remain
                // flat or continue in the same direction.
                if (!narrow(joint.seam, (std::min)(low[joint.before], low[joint.after]),
                    (std::max)(high[joint.before], high[joint.after]), queue)) break;
                const auto fitOtherEnd = [&](int first, int other) {
                    const int minimum = high[first] < low[joint.seam] ? low[joint.seam] : low[other];
                    const int maximum = low[first] > high[joint.seam] ? high[joint.seam] : high[other];
                    return narrow(other, minimum, maximum, queue);
                };
                if (!fitOtherEnd(joint.before, joint.after) || !fitOtherEnd(joint.after, joint.before)) break;
            }
        }
    };
    bool valid=false;int bestScore=0x7fffffff;std::vector<int> best;
    double amplitudeScale=1;
    for(int attempt=0;attempt<3;++attempt) {
        low=reliefMin;high=reliefMax;std::fill(queued.begin(),queued.end(),0);std::vector<int> queue;
        for (size_t v = 0; v < vertices.size(); ++v) {
            if (vertices[v].fixed >= 0) low[v] = high[v] = vertices[v].fixed;
            if (vertices[v].fixed >= 0 || !jointsAt[v].empty()) {
                queued[v] = 1;
                queue.push_back(static_cast<int>(v));
            }
        }
        for (int vertex : limitedVertices) if (!queued[vertex]) {
            queued[vertex] = 1;
            queue.push_back(vertex);
        }
        propagate(queue);
        valid=true;
        for(int v:order)if(!rejected[component[v]] && low[v]!=high[v]) {
            const double target=vertices[v].original+(vertices[v].target-vertices[v].original)*amplitudeScale;
            const int value=(std::max)(low[v],(std::min)(high[v],static_cast<int>(std::floor(target+.5))));
            low[v]=high[v]=value;queue.assign(1,v);queued[v]=1;propagate(queue);
        }
        if(valid)for(size_t i=0;i<cells.size();++i)if(cells[i].editable && !rejected[component[mapped[i*4]]]) {
            int z[4];for(int k=0;k<4;++k)z[k]=low[mapped[i*4+k]];
            const int slope=Pattern(z);if(!supported(static_cast<int>(i),slope)){valid=false;break;}
        }
        if(!valid){amplitudeScale*=.5;continue;}
        std::vector<int> patterns(cells.size(),-1),levels(cells.size());
        for(size_t i=0;i<cells.size();++i)if(cells[i].editable && !rejected[component[mapped[i*4]]]) {
            int z[4];for(int k=0;k<4;++k)z[k]=low[mapped[i*4+k]];
            patterns[i]=Pattern(z);levels[i]=(std::min)({z[0],z[1],z[2],z[3]});
        }
        std::vector<XY> bends;int score=0;
        for(size_t i=0;i<cells.size();++i) {
            const int p=patterns[i];if(p<1 || p>4)continue;
            const int dx=p==2 || p==4,dy=1-dx,x=cells[i].x,y=cells[i].y;
            const int prior=GetCellAt(x-dx,y-dy)?at[x-dx+side*(y-dy)]:-1;
            if(prior>=0 && patterns[prior]==p && levels[prior]==levels[i])continue;
            std::vector<XY> line;
            for(int step=0;;++step) {
                const int xx=x+step*dx,yy=y+step*dy;const int next=GetCellAt(xx,yy)?at[xx+side*yy]:-1;
                if(next<0 || patterns[next]!=p || levels[next]!=levels[i])break;
                line.emplace_back(xx,yy);
            }
            if(line.size()<8)continue;score+=static_cast<int>(line.size());
            for(size_t k=4;k+2<line.size();k+=6)bends.push_back(line[k]);
        }
        if(score<bestScore){bestScore=score;best=low;}
        if(bends.empty() || score<=(std::max)(7,static_cast<int>(cells.size()/300)))break;
        // Correct the height target itself, then solve the same strict graph
        // again. Each local bend is smooth and leaves pinned vertices intact.
        for(const auto& center:bends) {
            const double sign=(Hash(center.first,center.second,seed^0xBEADu)&1)?1.0:-1.0;
            for(int yy=-4;yy<=4;++yy)for(int xx=-4;xx<=4;++xx) {
                const int x=center.first+xx,y=center.second+yy;const double d=std::sqrt(double(xx*xx+yy*yy))/5;
                if(d>=1 || !GetCellAt(x,y))continue;const int cell=at[x+side*y];if(cell<0)continue;
            const int vertex=mapped[cell*4];if(vertices[vertex].fixed>=0 || highwaySections[vertex])continue;
                vertices[vertex].target+=sign*1.4*(1-d)*(1-d);
            }
        }
    }
    if(best.empty()){DiagLog("ORGANIC-HILL strict surface solve rejected");return;}
    low=std::move(best);
    // Fine refinement stays near the same continuous height target. In
    // particular, a steep tile may not be created against the local gradient
    // merely to increase the tile count.
    std::vector<std::vector<int>> incident(vertices.size());
    std::vector<int> patterns(cells.size(),0);
    std::vector<uint8_t> counted(cells.size(),0);
    int ordinary=0,steep=0;
    const auto patternAt=[&](int cell,int changed=-1,int value=0) {
        int z[4];for(int k=0;k<4;++k){const int v=mapped[cell*4+k];z[k]=v==changed?value:low[v];}
        return Pattern(z);
    };
    for(size_t i=0;i<cells.size();++i) {
        patterns[i]=patternAt(static_cast<int>(i));
        if(!cells[i].editable || rejected[component[mapped[i*4]]])continue;
        bool free=false;
        for(int k=0;k<4;++k){const int v=mapped[i*4+k];incident[v].push_back(static_cast<int>(i));free|=vertices[v].fixed<0;}
        counted[i]=free && !cells[i].cell->SlopeIndex && !cells[i].road;
        if(counted[i]){ordinary+=patterns[i]>0;steep+=patterns[i]>=13 && patterns[i]<=16;}
    }
    for(auto& group:incident){std::sort(group.begin(),group.end());group.erase(std::unique(group.begin(),group.end()),group.end());}
    const int wantedSteep=static_cast<int>(std::floor(ordinary*MapGenControls::SteepFraction(config_.slopeDensity)+.5));
    int adjustments=0;
    for(int pass=0;pass<2;++pass) {
        bool changed=false;
        for(int vertex:order) {
            const auto& point=vertices[vertex];
            if(point.fixed>=0 || rejected[component[vertex]] || incident[vertex].empty())continue;
            const int before=low[vertex];int bestValue=before,bestOrdinary=ordinary,bestSteep=steep;double bestCost=0;
            for(int step:{-1,1}) {
                const int value=before+step;if(value<reliefMin[vertex] || value>reliefMax[vertex] || std::abs(value-point.target)>1.1)continue;
                bool legal=true;for(int next:point.adjacent)if(std::abs(value-low[next])>1){legal=false;break;}
                if(!legal)continue;
                const auto height = [&](int corner) { return corner == vertex ? value : low[corner]; };
                for (int id : jointsAt[vertex]) {
                    const auto& joint = highwayJoints[id];
                    if (MapGenHighways::HasSharpGradeReversal(height(joint.before), height(joint.seam), height(joint.after))) {
                        legal = false;
                        break;
                    }
                }
                if (!legal) continue;
                int nextOrdinary=ordinary,nextSteep=steep;
                for(int cell:incident[vertex]) {
                    const int p=patternAt(cell,vertex,value);if(!supported(cell,p)){legal=false;break;}
                    if(p>=13 && p<=16 && !(patterns[cell]>=13 && patterns[cell]<=16)) {
                        const int peak=(p+1)%4,foot=(peak+2)%4;
                        if(vertices[mapped[cell*4+peak]].target-vertices[mapped[cell*4+foot]].target<.40){legal=false;break;}
                    }
                    if(counted[cell]){nextOrdinary+=(p>0)-(patterns[cell]>0);nextSteep+=(p>=13 && p<=16)-(patterns[cell]>=13 && patterns[cell]<=16);}
                }
                if(!legal)continue;
                const double cost=2.5*((value-point.target)*(value-point.target)-(before-point.target)*(before-point.target))
                    +5.0*(std::abs(nextSteep-wantedSteep)-std::abs(steep-wantedSteep));
                if(cost<bestCost-.0001){bestCost=cost;bestValue=value;bestOrdinary=nextOrdinary;bestSteep=nextSteep;}
            }
            if(bestValue==before)continue;
            low[vertex]=bestValue;ordinary=bestOrdinary;steep=bestSteep;changed=true;++adjustments;
            for(int cell:incident[vertex])patterns[cell]=patternAt(cell);
        }
        if(!changed)break;
    }
    DiagLog("HILL-RELIEF value=%d span=%.3f slopes=%d steep=%d target=%d moves=%d",config_.slopeDensity,reliefSpan,ordinary,steep,wantedSteep,adjustments);
#if RMG_DEV
    char proofFlag[4]={};const bool proof=GetEnvironmentVariableA("RMG_QA_VERIFY_CONNECTIONS",proofFlag,sizeof(proofFlag))>0;
#else
    const bool proof=false;
#endif
    auto originalScene=proof?CaptureTerrainConnections():MapGenConnections::Snapshot{};
    if(proof)for(const auto& s:cells)if(s.editable)originalScene.cells.at({s.x,s.y}).locked=false;
    struct Saved {size_t cell;MapCell value;uint8_t decoration;};std::vector<Saved> saved;
    const auto restore = [&](const Saved& entry) {
        const auto& s = cells[entry.cell];
        *s.cell = entry.value;
        if (!decorativeTerrain_.empty()) decorativeTerrain_[s.x + side * s.y] = entry.decoration;
    };
    int slopes=0;
    for(size_t i=0;i<cells.size();++i) {
        const auto& s=cells[i];if(!s.editable || rejected[component[mapped[i*4]]])continue;
        saved.push_back({i,*s.cell,decorativeTerrain_.empty()?uint8_t(0):decorativeTerrain_[s.x+side*s.y]});
        int z[4];for(int k=0;k<4;++k)z[k]=low[mapped[i*4+k]];
        const int slope=Pattern(z);auto* c=s.cell;const int originalSlope=c->SlopeIndex;
        c->Level=(std::min)({z[0],z[1],z[2],z[3]});c->SlopeIndex=slope;
        if(s.road)c->IsoTileTypeIndex=roadTile(static_cast<int>(i),slope);
        else if(slope){c->IsoTileTypeIndex=rampBaseIndex_+slope-1;c->Height=0;++slopes;}
        else if(originalSlope){c->IsoTileTypeIndex=clearTileIndex_;c->Height=0;}
        if(s.micro && !decorativeTerrain_.empty())decorativeTerrain_[s.x+side*s.y]|=0x40;
    }
    const auto actualSlope=[&](const MapCell* c) {
        if(!c || IsWaterTile(c) || (IsCliffFamilyTile(c) && !IsBigRampPiece(c)))return -1;
        const auto* f=TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        if(!f || !f->hasFrame || f->terrainType==15 || (IsShoreTile(c) && f->terrainType!=14))return -1;
        return f->rampType<19?static_cast<int>(f->rampType):-1;
    };
    for(const auto& entry:saved) {
        const auto& s=cells[entry.cell];const int a=actualSlope(s.cell);bool legal=a==s.cell->SlopeIndex;
        for(int d=0;d<4 && legal;++d) {
            const int nx=s.x+DX[d],ny=s.y+DY[d];
            const auto* next=GetCellAt(nx,ny);const int b=actualSlope(next);
            if (!s.road && a > 0 && next && IsShoreTile(next)) {
                const int z0 = s.cell->Level + Corners[a][EdgeA[d][0]];
                const int z1 = s.cell->Level + Corners[a][EdgeA[d][1]];
                if ((std::min)(z0, z1) <= next->Level && next->Level <= (std::max)(z0, z1)) {
                    legal = false;
                    break;
                }
            }
            if(b<0) {
                const auto* f=next?TileCellAttrAt(next->IsoTileTypeIndex,next->Height):nullptr;
                const bool wet=next && (IsWaterTile(next) || (IsShoreTile(next) && f && f->hasFrame && f->terrainType!=14));
                if(a && wet) {
                    const int v0=Corners[a][EdgeA[d][0]],v1=Corners[a][EdgeA[d][1]];
                    if((v0 || v1) && (s.cell->Level+v0!=next->Level || s.cell->Level+v1!=next->Level))legal=false;
                }
                continue;
            }
            for(int k=0;k<2;++k)legal&=s.cell->Level+Corners[a][EdgeA[d][k]]==next->Level+Corners[b][EdgeB[d][k]];
        }
        if(!legal)rejected[component[mapped[entry.cell*4]]]=1;
    }
    for(const auto& entry:saved)if(rejected[component[mapped[entry.cell*4]]]) restore(entry);
    if(proof) {
        auto after=CaptureTerrainConnections();
        for(const auto& s:cells)if(s.editable)after.cells.at({s.x,s.y}).locked=false;
        const auto priorAudit=MapGenConnections::Check(originalScene),afterAudit=MapGenConnections::Check(after);
        if(!MapGenConnections::PreservesHardConstraints(originalScene,after,priorAudit,afterAudit)) {
            ++s_connectionCheckFailures;std::printf("FAIL: organic surface preflight disagrees with complete-map validation\n");
            std::printf("HILL-PREFLIGHT before=%s after=%s\n",priorAudit.Json().c_str(),afterAudit.Json().c_str());
            for(const auto& e:originalScene.cells)if(e.second.locked) {
                const auto& a=e.second;const auto& b=after.cells.at(e.first);
                if(!b.locked || std::tie(a.tile,a.sub,a.level,a.ramp)!=std::tie(b.tile,b.sub,b.level,b.ramp))
                    std::printf("HILL-LOCK changed=(%d,%d) tile=%d/%d level=%d/%d slope=%d/%d locked=%d/%d\n",e.first.first,e.first.second,a.tile,b.tile,a.level,b.level,a.ramp,b.ramp,a.locked,b.locked);
            }
#if RMG_DEV
            char directory[MAX_PATH]={};if(GetEnvironmentVariableA("RMG_HILL_FAILURE_DIR",directory,sizeof(directory))) {
                const auto dump=[&](const MapGenConnections::Snapshot& scene,const char* suffix) {
                    const std::string name=std::string(directory)+"/"+std::to_string(config_.mapRngSeed)+suffix+".state";
                    if(GetFileAttributesA(name.c_str())!=INVALID_FILE_ATTRIBUTES)return;
                    std::ofstream out(name);out<<size_.mapWidth<<' '<<size_.mapHeight<<' '<<baseLevel_<<'\n';
                    for(const auto& e:scene.cells){const auto&c=e.second;const int mark=e.first.first+side*e.first.second;
                        out<<e.first.first<<' '<<e.first.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<' '<<(decorativeTerrain_.empty()?0:int(decorativeTerrain_[mark]))<<'\n';}
                };
                dump(originalScene,"-before");dump(after,"-rejected");
            }
#endif
            for(const auto& entry:saved)restore(entry);
        }
    }
    const auto pavedGrades = std::count_if(saved.begin(), saved.end(), [&](const Saved& original) {
        const auto& cell = cells[original.cell];
        return cell.paved && cell.cell->SlopeIndex != 0;
    });
    DiagLog("ORGANIC-HILL vertices=%zu surfaces=%zu slopes=%d paved-grade-rows=%zu micro=%d rejected=%zu",
        vertices.size(), cells.size(), slopes, static_cast<size_t>(pavedGrades / 3), microOnly ? 1 : 0,
        static_cast<size_t>(std::count(rejected.begin(), rejected.end(), uint8_t(1))));
}
