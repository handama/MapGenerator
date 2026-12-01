#include <windows.h>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <sstream>
#include <set>
#include "MapGen.h"

// File/tool adapter only; connection rules and validation live in the same
// MapGenConnectionAudit.cpp linked into FA2sp.dll.
struct TerrainConnectionTool
{
    static bool LoadTiles(RandomMapGenerator& map,const std::filesystem::path& ini,
                          const std::filesystem::path& tiles,const std::filesystem::path& ramps,int theater)
    {
        int running=0,loaded=0;
        for(int set=0;set<1000;++set) {
            wchar_t section[32]={},base[128]={};swprintf_s(section,L"TileSet%04d",set);
            const int count=GetPrivateProfileIntW(section,L"TilesInSet",0,ini.c_str());if(count<=0)continue;
            GetPrivateProfileStringW(section,L"FileName",L"",base,128,ini.c_str());
            map.tileCellAttrs_.resize(static_cast<size_t>(running+count));
            for(int k=0;k<count;++k) {
                wchar_t name[160]={};swprintf_s(name,L"%s%02d.%s",base,k+1,theater?L"sno":L"tem");
                auto path=tiles/name;
                // The supplied ramp override is shared by both supported theaters.
                if(_wcsnicmp(base,L"ramp",4)==0 && std::filesystem::exists(ramps/(std::wstring(name).substr(0,6)+L".tem")))
                    path=ramps/(std::wstring(name).substr(0,6)+L".tem");
                std::ifstream file(path,std::ios::binary);std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)),{});
                if(bytes.empty())continue;
                RandomMapGenerator::ParseTmpBuffer(map.tileCellAttrs_[running+k],bytes.data(),static_cast<int>(bytes.size()));++loaded;
            }
            running+=count;
        }
        return loaded>=250;
    }

    static int Run(int argc,wchar_t** argv)
    {
        if(argc<7){std::cerr<<"Usage: TerrainConnectionCheck INI_DIR TILE_DIR RAMP_DIR THEATER INPUT.txt REPORT.json [REPAIRED.txt]\n";return 2;}
        const int theater=_wtoi(argv[4]);if(theater<0 || theater>1)return 2;
        const std::filesystem::path iniDir=argv[1];RandomMapGenerator::s_gameIniDir=iniDir.wstring()+L"/";
        RandomMapGenerator::s_bUseHostData=true;
        auto map=std::make_unique<RandomMapGenerator>();
        if(!LoadTiles(*map,iniDir/(theater?L"snowmd.ini":L"temperatmd.ini"),argv[2],argv[3],theater))return 2;
        std::ifstream input(argv[5]);int width,height,datum;
        if(!(input>>width>>height>>datum) || width<1 || height<1 || width>256 || height>256)return 2;
        std::string line;std::getline(input,line);
        MapGenConfig cfg{};cfg.theater=theater;cfg.overrideMapWidth=width;cfg.overrideMapHeight=height;
        cfg.global=map->RollGlobalOptions(123);cfg.mapRngSeed=123;
        if(!map->GenerateMapBody(cfg))return 2;
        map->LoadGroundTypes();
        map->LoadOverlayTypes();
        map->LoadNeutralTechBuildings();
        auto scene=map->CaptureTerrainConnections();
        scene.baseLevel=datum;
        scene.bridgeRepairHuts.clear();
        for(auto& entry:scene.cells)entry.second={0,0,datum,0,false,false};
        std::set<MapGenConnections::XY> seen;
        std::set<MapGenConnections::XY> wheelObstacles;
        std::vector<std::string> buildingRecords;
        while(std::getline(input,line)) {
            if(line.empty())continue;
            if(line[0]=='#') {
                std::istringstream comment(line);
                std::string hash,kind,extra;
                comment>>hash>>kind;
                if(hash=="#" && (kind=="bridge-repair-hut" || kind=="wheel-obstacle" || kind=="building" || kind=="starting-point")) {
                    int x,y;
                    if (!(comment >> x >> y) || !map->GetCellAt(x,y)) return 2;
                    if (kind == "building") {
                        std::string name;
                        if (!(comment >> name) || (comment >> extra)) return 2;
                        const auto type = std::find_if(map->neutralTechBuildings_.begin(), map->neutralTechBuildings_.end(),
                            [&](const auto& b) { return !_stricmp(b.name, name.c_str()); });
                        const int foundationWidth = type == map->neutralTechBuildings_.end() ? 1 : type->width;
                        const int foundationHeight = type == map->neutralTechBuildings_.end() ? 1 : type->height;
                        auto& foundation = scene.foundations.emplace_back();
                        for (int row = 0; row < foundationHeight; ++row)
                            for (int col = 0; col < foundationWidth; ++col)
                                if (map->GetCellAt(x + col, y + row)) foundation.emplace_back(x + col, y + row);
                        if (argc > 7) buildingRecords.push_back(line);
                    } else {
                        if (comment >> extra) return 2;
                        if (kind == "bridge-repair-hut") scene.bridgeRepairHuts.emplace_back(x,y);
                        else if (kind == "starting-point") scene.startingPoints.emplace_back(x,y);
                        else wheelObstacles.emplace(x,y);
                    }
                }
                continue;
            }
            std::istringstream in(line);int x,y,tile,sub,level,ramp=-1,locked=0,mark=0,overlay=-1,overlayData=0;
            if(!(in>>x>>y>>tile>>sub>>level))return 2;
            in>>ramp;
            if(in)in>>locked;
            if(in)in>>mark;
            if(in)in>>overlay;
            if(in)in>>overlayData;
            if(!map->GetCellAt(x,y) || level<0 || level>12 || sub<0 || sub>255)return 2;
            if(ramp<0){const auto* attr=map->TileCellAttrAt(tile,sub);ramp=attr?attr->rampType:0;}
            MapGenConnections::Cell cell{tile,sub,level,ramp,locked!=0,false,false,overlay,overlayData};
            MapCell temporary{};temporary.IsoTileTypeIndex=tile;cell.sand=map->IsGreenGroundTile(&temporary);
            const MapGenConnections::XY at{x,y};if(!seen.insert(at).second)return 2;
            scene.cells[at]=cell;
        }
        if (!wheelObstacles.empty()) scene.terrainObjects = std::make_shared<const std::set<MapGenConnections::XY>>(wheelObstacles);
        auto result=MapGenConnections::Check(scene);
        if(argc>7) {
            result=MapGenConnections::Repair(scene).after;
            std::ofstream repaired(argv[7]);repaired<<width<<' '<<height<<' '<<datum<<'\n';
            for(const auto& hut:scene.bridgeRepairHuts)repaired<<"# bridge-repair-hut "<<hut.first<<' '<<hut.second<<'\n';
            for (const auto& start : scene.startingPoints) repaired << "# starting-point " << start.first << ' ' << start.second << '\n';
            for (const auto& record : buildingRecords) repaired << record << '\n';
            for(const auto& at:wheelObstacles)repaired<<"# wheel-obstacle "<<at.first<<' '<<at.second<<'\n';
            for (const auto& entry : scene.cells) {
                const auto& c = entry.second;
                repaired << entry.first.first << ' ' << entry.first.second << ' ' << c.tile << ' ' << c.sub << ' '
                    << c.level << ' ' << c.ramp << ' ' << c.locked << " 0 " << c.overlay << ' ' << c.overlayData << '\n';
            }
            if(!repaired)return 2;
        }
        MapGenConnections::AuditBridgeRepairHuts(scene, result);
        MapGenConnections::AuditCliffStyle(scene, result);
        MapGenConnections::AuditShoreStyle(scene, result);
        MapGenConnections::AuditShoreCoverage(scene, result);
        std::ofstream report(argv[6]);report<<result.Json();if(!report)return 2;
        std::cout<<"pieces="<<result.pieces.size()<<" hard_errors="<<result.HardErrors()<<" issues="<<result.issues.size()<<'\n';
        return result.HardErrors()?1:0;
    }
};

int wmain(int argc,wchar_t** argv)
{
    try{return TerrainConnectionTool::Run(argc,argv);}
    catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}
}
