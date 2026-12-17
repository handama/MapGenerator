#include <windows.h>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <set>
#include "MapGen.h"

// File/tool adapter only; connection rules and validation live in the same
// MapGenConnectionAudit.cpp linked into FA2sp.dll.
struct TerrainConnectionTool
{
    using TileRanges = std::map<std::wstring,std::pair<int,int>>;

    static bool LoadTiles(RandomMapGenerator& map,const std::filesystem::path& ini,
                          const std::filesystem::path& tiles,const std::filesystem::path& ramps,int theater,
                          TileRanges* ranges=nullptr)
    {
        int running=0,loaded=0;
        for(int set=0;set<1000;++set) {
            wchar_t section[32]={},base[128]={};swprintf_s(section,L"TileSet%04d",set);
            const int count=GetPrivateProfileIntW(section,L"TilesInSet",0,ini.c_str());if(count<=0)continue;
            GetPrivateProfileStringW(section,L"FileName",L"",base,128,ini.c_str());
            if (ranges) {
                std::wstring stem=base;
                std::transform(stem.begin(),stem.end(),stem.begin(),::towlower);
                ranges->emplace(stem,std::make_pair(running,count));
            }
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

    static void AddIceVariants(const RandomMapGenerator& map, MapGenConnections::Snapshot& scene,
                               const TileRanges& ranges)
    {
        // Ice cliff, flank and wet-cliff art has its own native tile IDs in
        // SNOW. Transfer endpoint semantics only when BOTH TMPs prove the
        // same occupied indices, height, terrain and slope. WClifx10 in the
        // shipped theater, for example, has a missing frame versus WCliff10.
        for (const auto& pair : {std::pair{L"cliff",L"clifx"},std::pair{L"ramp",L"rmpx"},
                                 std::pair{L"wcliff",L"wclifx"}}) {
            const auto from=ranges.find(pair.first),to=ranges.find(pair.second);
            if(from==ranges.end()||to==ranges.end()) continue;
            for(int slot=0;slot<(std::min)(from->second.second,to->second.second);++slot) {
                const int base=from->second.first+slot, variant=to->second.first+slot;
                if(!scene.shapes.count(base)) continue;
                auto shape=scene.shapes.at(base);
                const auto* info=map.TileCellAttrAt(variant,0);
                if(!info || info->cellsInX!=shape.width || info->cellsInY!=shape.height || shape.frames.empty()) continue;
                bool identical=true;
                for(int sub=0;sub<shape.width*shape.height;++sub) {
                    const auto* a=map.TileCellAttrAt(base,sub);
                    const auto* b=map.TileCellAttrAt(variant,sub);
                    if(!a || !b || a->hasFrame!=b->hasFrame || (a->hasFrame &&
                        std::tie(a->heightOffset,a->terrainType,a->rampType)!=std::tie(b->heightOffset,b->terrainType,b->rampType))) {
                        identical=false; break;
                    }
                }
                if (identical) {shape.tile=variant;scene.shapes[variant]=std::move(shape);}
            }
        }
    }

    static void WriteWaterApproach(std::ostream& file,const MapGenConnections::Snapshot& scene,
                                   const MapGenConnections::WheelNetwork& wheels,MapGenConnections::XY cap,
                                   MapGenConnections::XY firstWet,MapGenConnections::XY step)
    {
        using namespace MapGenConnections;
        const auto [dx,dy] = step;
        const int datum = scene.cells.at(firstWet).level;
        const int apron = MapGenBridgeTiles::ApproachRows(true);
        int broadWaterRows = 0, dryRows = 0;
        std::optional<XY> bank, exit;
        for (XY at = firstWet;; at = {at.first+dx,at.second+dy}) {
            const auto center = scene.cells.find(at);
            if (center == scene.cells.end() || !InsideLocalSize(scene,at,center->second)) break;
            int wet = 0, available = 0;
            for (int lane = -1; lane <= 1; ++lane) {
                const auto cell = scene.cells.find({at.first+lane*dy,at.second+lane*dx});
                if (cell == scene.cells.end()) continue;
                ++available;
                if (IsWetSurface(scene,cell->second)) ++wet;
            }
            if (wet >= 2) ++broadWaterRows;
            dryRows = available == 3 && !wet ? dryRows+1 : 0;
            if (dryRows == apron) {
                bank = at;
                break;
            }
            if (wet && PavedScenicBridgeLeavesMap(scene,at,dx != 0,dx+dy,datum)) {
                exit = at;
                break;
            }
        }
        // This independent readback describes the visible corridor. The
        // generator must still fit the native end pieces and verify access.
        file << ",\"water_approach\":{\"broad_water_rows\":" << broadWaterRows
             << ",\"cap_vehicle_group\":" << wheels.Component(cap);
        if (bank) file << ",\"far_approach\":[" << bank->first << ',' << bank->second
                       << "],\"far_vehicle_group\":" << wheels.Component(*bank);
        if (exit) file << ",\"water_exit\":[" << exit->first << ',' << exit->second << ']';
        file << '}';
    }

    static bool WriteHighwayNetwork(const RandomMapGenerator& map,const MapGenConnections::Snapshot& scene,
                                    const std::filesystem::path& path)
    {
        using namespace MapGenConnections;
        using namespace MapGenHighways;
        std::ofstream file(path);
        if (!file) return false;
        const auto roads = HighwayNetworks(scene);
        const WheelNetwork wheels(scene,map.OccupiedLandCells(scene),false,false);
        std::map<int,int> sharedComponents;
        int cliffCaps = 0, waterCaps = 0, rampCaps = 0;
        file << "{\"components\":[";
        for (size_t i = 0; i < roads.size(); ++i) {
            std::map<int,std::vector<XY>> wheelCoverage;
            for (const auto at : roads[i]) {
                const int overlay = scene.cells.at(at).overlay;
                const bool pavedDeck = MapGenBridgeTiles::PavedHigh(overlay) || MapGenBridgeTiles::PavedLow(overlay);
                const int group = pavedDeck ? wheels.DeckComponent(at) : wheels.Component(at);
                wheelCoverage[group].push_back(at);
            }
            for (const auto& entry : wheelCoverage) if (entry.first >= 0) ++sharedComponents[entry.first];
            if (i) file << ',';
            file << "{\"centerline\":" << roads[i].size() << ",\"vehicle_groups\":[";
            bool first = true;
            for (const auto& [group,points] : wheelCoverage) {
                if (!first) file << ',';
                first = false;
                file << "{\"id\":" << group << ",\"cells\":" << points.size() << ",\"coordinates\":[";
                for (size_t j = 0; j < points.size(); ++j) {
                    if (j) file << ',';
                    file << '[' << points[j].first << ',' << points[j].second << ']';
                }
                file << "]}";
            }
            file << "],\"caps\":[";
            first = true;
            for (const auto at : roads[i]) {
                const auto& cell = scene.cells.at(at);
                const auto art = scene.roadShapes.find(cell.tile);
                if (art == scene.roadShapes.end() || art->second.family != static_cast<int>(Family::End)) continue;
                const auto& piece = Pieces[art->second.slot];
                const auto frame = std::find_if(art->second.frames.begin(),art->second.frames.end(),
                    [&](const Frame& f) { return f.sub == cell.sub; });
                if (frame == art->second.frames.end() || frame->x != piece.centerX || frame->y != piece.centerY) continue;
                const int heading = (piece.road.front().direction/2+1)%4;
                constexpr std::array<XY,4> steps{{{1,0},{0,1},{-1,0},{0,-1}}};
                const auto [dx,dy] = steps[heading];
                struct Barrier { XY at; bool water; };
                std::optional<XY> rampAhead;
                const auto blocked = [&]() -> std::optional<Barrier> {
                    // Report the first terrain barrier on the road's
                    // outward bearing. A wall covers the center lane or
                    // both shoulders of the same row within the apron.
                    for (int n = 1; n <= 2*MapGenBridgeTiles::ApproachRows(true); ++n) {
                        const XY mid{at.first+n*dx,at.second+n*dy};
                        const auto middle = scene.cells.find(mid);
                        if (middle == scene.cells.end() || !InsideLocalSize(scene,mid,middle->second)) break;
                        int weight = 0, rampWeight = 0;
                        for (int lane = -1; lane <= 1; ++lane) {
                            const auto land = scene.cells.find({mid.first+dy*lane,mid.second+dx*lane});
                            if (land == scene.cells.end()) continue;
                            const auto shape = scene.shapes.find(land->second.tile);
                            if (shape != scene.shapes.end() && (shape->second.kind == Kind::Cliff
                                || shape->second.kind == Kind::WaterCliff)) weight += lane ? 1 : 2;
                            if (shape != scene.shapes.end() && shape->second.kind == Kind::Ramp)
                                rampWeight += lane ? 1 : 2;
                        }
                        if (weight >= 2) return Barrier{mid,false};
                        if (IsWetSurface(scene,middle->second)) return Barrier{mid,true};
                        // A road ending beside a cliff ramp must be visible
                        // to the audit even if there is no vertical wall.
                        // Ordinary one-step ground slopes use terrain art
                        // outside Kind::Ramp and do not trigger this check.
                        if (n <= 2 && rampWeight >= 2 && !rampAhead) rampAhead = mid;
                    }
                    return std::nullopt;
                }();
                if (!first) file << ',';
                first = false;
                file << "{\"x\":" << at.first << ",\"y\":" << at.second << ",\"heading\":\""
                    << "ESWN"[heading] << '"';
                if (blocked) {
                    if (blocked->water) ++waterCaps;
                    else ++cliffCaps;
                    file << (blocked->water ? ",\"water_ahead\":[" : ",\"cliff_ahead\":[")
                         << blocked->at.first << ',' << blocked->at.second << ']';
                    if (blocked->water) WriteWaterApproach(file,scene,wheels,at,blocked->at,{dx,dy});
                }
                if (rampAhead) {
                    ++rampCaps;
                    file << ",\"cliff_ramp_ahead\":[" << rampAhead->first << ',' << rampAhead->second << ']';
                }
                file << '}';
            }
            file << "]}";
        }
        const auto splitGroups = std::count_if(sharedComponents.begin(),sharedComponents.end(),
            [](const auto& entry) { return entry.second > 1; });
        // A connected road network can still run near a corner. Read back
        // the physical edge-to-edge crossing and its partition independently.
        const auto throughCliffs = FindBalancedHighway(scene,true);
        file << "],\"vehicle_groups_with_separate_paved_roads\":" << splitGroups
             << ",\"paved_caps_facing_cliff\":" << cliffCaps
             << ",\"paved_caps_facing_cliff_ramp\":" << rampCaps
             << ",\"paved_caps_facing_water\":" << waterCaps
             << ",\"balanced_cliff_trunk\":{\"passes\":" << (throughCliffs.Balanced() ? "true" : "false")
             << ",\"centerline\":" << throughCliffs.centerline.size() << ",\"smaller_area\":" << throughCliffs.smaller
             << ",\"larger_area\":" << throughCliffs.larger << ",\"cliff_rise\":" << throughCliffs.cliffRise << '}'
             << ",\"paved_low_bridges\":[";
        bool firstBridge = true;
        for (const auto& ends : BridgeRepairSpans(scene)) {
            const auto first = ends[0].center, last = ends[1].center;
            if (!MapGenBridgeTiles::PavedLow(scene.cells.at(first).overlay)) continue;
            const auto travel = MeasurePavedLowBridge(scene,first,last);
            if (!firstBridge) file << ',';
            firstBridge = false;
            file << "{\"first\":[" << first.first << ',' << first.second << "],\"last\":["
                 << last.first << ',' << last.second << "],\"crossing_steps\":" << travel.crossing
                 << ",\"nearby_detour_steps\":" << travel.nearbyDetour << ",\"worth_building\":"
                 << (travel.WorthBuilding() ? "true}" : "false}");
        }
        const int branchLimit = ShortHighwayBranchLimit(scene);
        file << "],\"short_branch_limit\":" << branchLimit << ",\"short_branches\":[";
        bool firstBranch = true;
        for (const auto& spur : ShortHighwaySideRoads(scene,branchLimit)) {
            const auto cap = spur.approach.front();
            if (!firstBranch) file << ',';
            firstBranch = false;
            file << "{\"cap\":[" << cap.first << ',' << cap.second << "],\"junction\":["
                << spur.junction.first << ',' << spur.junction.second << "],\"length\":" << spur.approach.size() << '}';
        }
        file << "],\"short_loop_arms\":[";
        bool firstArm = true;
        for (const auto& loop : ShortHighwayLoopArms(scene)) {
            if (!firstArm) file << ',';
            firstArm = false;
            file << "{\"first\":[" << loop.first.first << ',' << loop.first.second << "],\"last\":["
                << loop.last.first << ',' << loop.last.second << "],\"perimeter\":" << loop.perimeter << '}';
        }
        file << "]}\n";
        return static_cast<bool>(file);
    }

    // Export the same physical runs used by the hard terrain audit. Unlike
    // the general contour export, this identifies the owning wall or ramp
    // for every step, including the derived +2 tread between two ramp wings.
    static void WriteCliffDirectionRuns(std::ostream& out,const MapGenConnections::Snapshot& scene,
        const MapGenConnections::Audit& audit)
    {
        using namespace MapGenConnections;
        const auto runs = CliffDirectionRuns(scene,audit);
        out << '[';
        for (size_t i = 0; i < runs.size(); ++i) {
            const auto& run = runs[i];
            if (i) out << ',';
            out << "{\"at\":[" << run.at.first << ',' << run.at.second << "],\"datum\":" << run.datum
                << ",\"length\":" << run.length << ",\"half_cell_steps\":[";
            for (size_t j = 0; j < run.steps.size(); ++j) {
                const auto& step = run.steps[j];
                const auto& piece = step.piece;
                const auto& shape = scene.shapes.at(piece.tile);
                if (j) out << ',';
                out << "{\"from\":[" << step.from.first << ',' << step.from.second << "],\"to\":["
                    << step.to.first << ',' << step.to.second << "],\"tile\":" << piece.tile
                    << ",\"slot\":" << shape.slot << ",\"origin\":[" << piece.x << ',' << piece.y
                    << "],\"ramp\":" << (shape.kind == Kind::Ramp ? "true" : "false")
                    << ",\"editable_ports\":" << (step.replaceable ? "true}" : "false}");
            }
            out << "]}";
        }
        out << "]\n";
    }

    static int Run(int argc,wchar_t** argv)
    {
        const bool corpus = argc == 7 && std::wstring(argv[1]) == L"--corpus";
        if (corpus) { --argc; ++argv; }
        std::filesystem::path contourPath, directionRuns, startingRoutes, highways, aprons;
        while (argc >= 3) {
            const std::wstring option = argv[1];
            if (option == L"--contour-paths") contourPath = argv[2];
            else if (option == L"--dry-apron-contacts") aprons = argv[2];
            else if (option == L"--cliff-direction-runs") directionRuns = argv[2];
            else if (option == L"--starting-routes") startingRoutes = argv[2];
            else if (option == L"--highway-network") highways = argv[2];
            else break;
            argc -= 2;
            argv += 2;
        }
        if((!corpus && (argc<7 || argc>8)) || (corpus && argc != 6)){std::cerr<<"Usage: TerrainConnectionCheck [--contour-paths FILE] [--cliff-direction-runs FILE] INI_DIR TILE_DIR RAMP_DIR THEATER INPUT.txt REPORT.json [REPAIRED.txt], or --corpus INI_DIR TILE_DIR RAMP_DIR THEATER INPUT.txt (writes JSON on stdout)\n";return 2;}
        const int theater=_wtoi(argv[4]);if(theater<0 || theater>1)return 2;
        const std::filesystem::path iniDir=argv[1];RandomMapGenerator::s_gameIniDir=iniDir.wstring()+L"/";
        RandomMapGenerator::s_bUseHostData=true;
        auto map=std::make_unique<RandomMapGenerator>();
        TileRanges ranges;
        if(!LoadTiles(*map,iniDir/(theater?L"snowmd.ini":L"temperatmd.ini"),argv[2],argv[3],theater,
                      corpus && theater ? &ranges : nullptr))return 2;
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
        if (corpus && theater) AddIceVariants(*map,scene,ranges);
        scene.baseLevel=datum;
        scene.localSize = {};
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
                if (hash == "#" && kind == "local-size") {
                    auto& local = scene.localSize;
                    if (!(comment >> local.left >> local.top >> local.width >> local.height)
                        || local.width <= 0 || local.height <= 0 || (comment >> extra)) return 2;
                    if (argc > 7) buildingRecords.push_back(line);
                    continue;
                }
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
            if(!map->GetCellAt(x,y) || level<0 || level>(corpus ? 255 : 12) || sub<0 || sub>255)return 2;
            if(ramp<0){const auto* attr=map->TileCellAttrAt(tile,sub);ramp=attr?attr->rampType:0;}
            MapGenConnections::Cell cell{tile,sub,level,ramp,locked!=0,false,false,overlay,overlayData};
            MapCell temporary{};temporary.IsoTileTypeIndex=tile;cell.sand=map->IsGreenGroundTile(&temporary);
            const MapGenConnections::XY at{x,y};if(!seen.insert(at).second)return 2;
            scene.cells[at]=cell;
        }
        if (!wheelObstacles.empty()) scene.terrainObjects = std::make_shared<const std::set<MapGenConnections::XY>>(wheelObstacles);
        MapGenConnections::DryApronContacts contacts;
        if (!aprons.empty()) {
            std::ifstream records(aprons);
            if (!records) return 2;
            MapGenConnections::XY bank,face;
            while (records >> bank.first >> bank.second >> face.first >> face.second)
                contacts.emplace(bank,face);
            if (!records.eof()) return 2;
        }
        auto result=MapGenConnections::CheckWithApronEvidence(scene,contacts);
        if (corpus) {
            MapGenConnections::WriteCorpusContours(std::cout,scene,result,theater!=0);
            return std::cout ? 0 : 2;
        }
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
        if (!contourPath.empty()) {
            std::ofstream contours(contourPath);
            MapGenConnections::WriteNativeContourPaths(contours,scene,result);
            contours.close();
            if (!contours) return 2;
        }
        if (!directionRuns.empty()) {
            std::ofstream output(directionRuns);
            WriteCliffDirectionRuns(output,scene,result);
            output.close();
            if (!output) return 2;
        }
        if (!startingRoutes.empty()) {
            using namespace MapGenConnections;
            std::ofstream routes(startingRoutes);
            auto whole = scene;
            whole.localSize = {};
            const auto occupied = map->OccupiedLandCells(scene);
            const auto describe = [&](const Snapshot& draft, XY origin) {
                const auto parents = LandRouteParents(draft,origin,occupied);
                int lowest = (std::numeric_limits<int>::max)();
                for (const auto& entry : parents) {
                    const auto& cell = draft.cells.at(entry.first);
                    if (!cell.ramp && IsDryIslandCell(draft,cell)) lowest = (std::min)(lowest,cell.level);
                }
                routes << "{\"reachable_cells\":" << parents.size() << ",\"lowest_ground\":";
                if (lowest == (std::numeric_limits<int>::max)()) routes << "null";
                else routes << lowest;
                routes << '}';
            };
            routes << '[';
            for (size_t i = 0; i < scene.startingPoints.size(); ++i) {
                if (i) routes << ',';
                const XY at = scene.startingPoints[i];
                routes << "\n{\"at\":[" << at.first << ',' << at.second << "],\"level\":" << scene.cells.at(at).level;
                routes << ",\"full_diamond\":";
                describe(whole,at);
                routes << ",\"local_size\":";
                describe(scene,at);
                routes << '}';
            }
            routes << "\n]\n";
            if (!routes) return 2;
        }
        MapGenConnections::AuditBridgeRepairHuts(scene, result);
        MapGenConnections::AuditCliffStyle(scene, result);
        MapGenConnections::AuditShoreStyle(scene, result);
        MapGenConnections::AuditMacroTerrain(scene, result);
        MapGenConnections::AuditShoreCoverage(scene, result);
        MapGenConnections::AuditWaterShoreDirection(scene,result,MapGenConnections::DirectionRule::Preferred);
        MapGenConnections::AuditCliffDirection(scene,result,MapGenConnections::DirectionRule::Preferred);
        MapGenConnections::AuditCliffRampSpacing(scene,result);
        if (!highways.empty() && !WriteHighwayNetwork(*map,scene,highways)) return 2;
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
