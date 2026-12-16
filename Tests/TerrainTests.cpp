#include <windows.h>
#include <cstdint>
#include <cwctype>
#include <cstddef>
#include <string>
#include <vector>
#include <algorithm>
#include <array>
#include <bitset>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <set>
#include <map>
#include <filesystem>
#include <fstream>
#include <iterator>
#include "MapGen.h"
#include "MapGenContourPath.h"
#include "MapGenContourReturn.h"
#include "MapGenLandformOutline.h"
#include "MapGenMacroTerrain.h"
#include "MapGenConnections.h"
#include "MapGenControls.h"
#include "MapGenHillSurface.h"
#include "MapGenBridgeTiles.h"
#include "MapGenOre.h"
#include "MapGenRoadConnections.h"
#include "MapGenShorePath.h"
#include "MapGenWoodBridges.h"
#include <sstream>

struct TerrainTests
{
    inline static int failures = 0;
    inline static int roadDensity = 70;
    inline static std::filesystem::path rampDir;

    // Geometry regressions use temperate only, as requested by the user.
    static const std::vector<int>& TestTheaters() {static const std::vector<int> values{0};return values;}

    void MacroTerrainLengthSensitivity()
    {
        using namespace MapGenMacroTerrain;
        for (const bool circular : {false,true}) {
            const double start=circular ? .32 : .40;
            const double end=circular ? .75 : 1.80;
            Check(std::abs(ResidualLimit(30,circular)-start)<1e-9
                && std::abs(ResidualLimit(100,circular)-(start+(end-start)*70./95.))<1e-9
                && std::abs(ResidualLimit(125,circular)-end)<1e-9
                && std::abs(ResidualLimit(150,circular)-end)<1e-9,
                "macro fit tolerance increases uniformly from 30 to 125 cells, then stays fixed");
        }
        const auto bank=[](int length,double amplitude) {
            std::vector<Point> points;
            for (int x=0; x<=length; ++x)
                points.emplace_back(x,amplitude*std::sin(x*3.141592653589793/9.));
            return points;
        };
        Check(Scan({{0,0},{30,0}},false).empty(),"a 30-cell exact line is within the limit");
        Check(!Scan({{0,0},{31,0}},false).empty(),"a 31-cell exact line must be flagged");
        Check(Scan(bank(39,.98),false).empty(),"visible bends can break a 39-cell straight fit");
        const auto longBank=Scan(bank(100,.98),false);
        Check(longBank.size()==1 && !longBank.front().circular && longBank.front().length>98,
            "the same bends sustained for 100 cells form a long near-straight reach");
        Check(Scan(bank(100,2.45),false).empty(),"larger bends can break a 100-cell straight fit");
        const auto extendedBank=Scan(bank(125,2.45),false);
        Check(!extendedBank.empty() && !extendedBank.front().circular && extendedBank.front().length>118,
            "larger bends sustained for 125 cells still form a long near-straight reach");

        const std::vector<Point> brokenBank{{0,0},{37,0},{43,8},{49,-10},{56,7},{63,0},{100,0}};
        const auto* bankEnd=brokenBank.data()+brokenBank.size();
        Check(!SimpleReach(brokenBank.data(),bankEnd,FitModelToWindow(brokenBank.data(),bankEnd),nullptr,0.),
            "a high-deviation middle breaks the fit of the full 100-cell span");
        const auto flanks=Scan(brokenBank,false);
        Check(flanks.size()==2 && !flanks[0].circular && !flanks[1].circular
            && flanks[0].length>30 && flanks[0].measuredEnd.first<43
            && flanks[1].length>30 && flanks[1].measuredStart.first>56,
            "a rejected full-span fit still reports both excessively straight flanks independently");

        const std::vector<Point> shortFlanks{{0,0},{25,0},{36,11},{49,-11},{63,9},{75,0},{100,0}};
        Check(Scan(shortFlanks,false).empty(),"distinct short flanks are not counted as one long reach");
    }

    void OrderedContourPlan()
    {
        using namespace MapGenContours;
        constexpr int width = 28, height = 19;
        std::vector<ContourSurface> ground(width*height,{0,false});
        const auto paint = [&](int left,int top,int right,int bottom,ContourSurface value) {
            for (int y = top; y < bottom; ++y) for (int x = left; x < right; ++x)
                ground[x+y*width] = value;
        };
        paint(3,3,10,13,{4,false});
        paint(12,3,18,13,{4,false});
        paint(10,13,11,14,{4,false}); // Shares a corner, but not a face.
        paint(5,5,7,8,{0,true});
        paint(2,4,3,10,{0,true});
        paint(21,4,25,14,{0,true});
        const auto plan = ContourPlan::Trace(width,height,ground);
        const ContourPlane cliff{0,4}, shore{0,0};
        const auto outer = plan.Locate(cliff,CliffRimEdge({3,3},0));
        const auto hole = plan.Locate(cliff,CliffRimEdge({4,5},1));
        const auto facing = plan.Locate(cliff,CliffRimEdge({17,6},1));
        const auto diagonal = plan.Locate(cliff,CliffRimEdge({10,13},0));
        const auto bank = plan.Locate(shore,CliffRimEdge({20,6},1));
        Check(outer && hole && facing && diagonal && bank,"one plan indexes dry cliffs, wet cliffs and shores");
        if (!outer || !hole || !facing || !diagonal || !bank) return;
        Check(outer->contour != hole->contour && outer->contour != diagonal->contour,
            "hole and diagonal terrace retain separate rings");
        const auto& rim = plan.Contours()[outer->contour];
        Check(rim.closed && plan.Contours()[hole->contour].closed && plan.Contours()[bank->contour].closed,
            "exterior, pit and water boundaries are closed");
        Check(rim.edges.size() == 34 && plan.Contours()[hole->contour].edges.size() == 10
            && plan.Contours()[bank->contour].edges.size() == 28,"closed rings have the complete lattice edge count");
        Check(plan.Edge(*hole).family == ContourFamily::WaterCliff && plan.Edge(*bank).family == ContourFamily::Shore
            && std::any_of(rim.edges.begin(),rim.edges.end(),[](const ContourEdge& edge) {
                return edge.family == ContourFamily::WaterCliff;
            }),"a rim can change from dry to wet art without losing its contour identity");
        const auto wrap = plan.Advance({outer->contour,rim.edges.size()-1},false);
        Check(wrap && wrap->edge == 0 && plan.Distance({outer->contour,rim.edges.size()-1},*wrap,false) == 1,
            "distance follows a closed ring across its seam");
        const auto nearest = plan.Project(cliff,{15,6},1);
        const auto attached = plan.Project(cliff,{15,6},1,outer->contour);
        Check(nearest && nearest->contour == facing->contour && attached && attached->contour == outer->contour
            && !plan.Distance(*outer,*nearest,false),"a fixed socket follows its own ring even beside a closer parallel wall");

        std::fill(ground.begin(),ground.end(),ContourSurface{0,false});
        paint(0,0,3,height,{4,false});
        const auto cut = ContourPlan::Trace(width,height,ground);
        Check(cut.Contours().size() == 1 && !cut.Contours().front().closed
            && cut.Contours().front().edges.size() == height,"a map-edge cliff has only the real interior edges");
        if (cut.Contours().size() != 1) return;
        Check(!cut.Advance({0,height-1},false) && !cut.Advance({0,0},true)
            && cut.Distance({0,0},{0,height-1},false) == height-1
            && !cut.Distance({0,height-1},{0,0},false),"an open contour cannot wrap across the map boundary");
    }

    void SharedContourReachability()
    {
        MapGenContours::ContourReturn<int,int,std::hash<int>> guide;
        guide.Seed(0,0);
        guide.Seed(9,9);
        guide.Seed(9,9);
        int bridgeChecks = 0;
        const auto expand = [&](int cursor, const auto& visit) {
            const auto clear = [] { return true; };
            if (cursor == 0) visit(1,1,clear);
            if (cursor == 9) visit(7,7,clear);
            if (cursor == 1 || cursor == 7) {
                visit(2,2,[&] { ++bridgeChecks; return true; });
                visit(6,6,[] { return false; });
            }
        };
        Check(guide.StepsLeft(2,1,expand) == -1 && guide.Size() == 4,
            "the two goals index only reachable ports within the first step");
        Check(guide.StepsLeft(2,2,expand) == 2 && guide.StepsLeft(2,1,expand) == -1,
            "the guide resumes at the saved frontier and respects the caller's depth");
        Check(guide.StepsLeft(6,2,expand) == -1 && bridgeChecks == 1 && guide.Size() == 5,
            "blocked footprints stay out of the guide and an accepted port is only indexed once");
    }

    void LoadRampAttrs(RandomMapGenerator& map)
    {
        if (map.tileCellAttrs_.size() < static_cast<size_t>(map.slopeSetPiecesIndex_ + 10))
            map.tileCellAttrs_.resize(static_cast<size_t>(map.slopeSetPiecesIndex_ + 10));
        for (int i = 0; i < 10; ++i)
        {
            wchar_t name[32] = {};
            swprintf_s(name, L"ramp%02d.tem", i + 1);
            std::ifstream file(rampDir / name, std::ios::binary);
            std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)), {});
            Check(!bytes.empty(), "actual ramp TMP available");
            RandomMapGenerator::ParseTmpBuffer(map.tileCellAttrs_[map.slopeSetPiecesIndex_ + i],
                bytes.data(), static_cast<int>(bytes.size()));
        }
    }
    void LoadTheaterFixture(RandomMapGenerator& map, int theater)
    {
        const auto root = rampDir.parent_path().parent_path()
            / L"MapGenerator-master" / L"Tile\u8d44\u6e90"
            / (theater ? L"\u96ea\u5730" : L"\u6e29\u548c");
        const auto ini = std::filesystem::path(RandomMapGenerator::s_gameIniDir)
            / (theater ? L"snowmd.ini" : L"temperatmd.ini");
        int running = 0, loaded = 0;
        for (int set = 0; set < 1000; ++set)
        {
            wchar_t section[32] = {}, base[128] = {};
            swprintf_s(section, L"TileSet%04d", set);
            const int count = GetPrivateProfileIntW(section, L"TilesInSet", 0, ini.c_str());
            if (count <= 0) continue;
            GetPrivateProfileStringW(section, L"FileName", L"", base, 128, ini.c_str());
            map.tileCellAttrs_.resize(static_cast<size_t>(running + count));
            for (int k = 0; k < count; ++k)
            {
                wchar_t name[160] = {};
                swprintf_s(name, L"%s%02d.%s", base, k + 1, theater ? L"sno" : L"tem");
                std::ifstream file(root / name, std::ios::binary);
                std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)), {});
                if (bytes.empty()) continue;
                RandomMapGenerator::ParseTmpBuffer(map.tileCellAttrs_[running + k],
                    bytes.data(), static_cast<int>(bytes.size()));
                ++loaded;
            }
            running += count;
        }
        std::printf("theater fixture loaded=%d tiles=%d\n", loaded, running);
        Check(loaded >= 250, "real theater TMP fixture is available");
    }

    int FrozenTemperateTile(int tile,int theater)
    {
        if(!theater)return tile;
        static std::map<int,int> snow;
        if(snow.empty()) {
            using Key=std::pair<std::wstring,int>;std::map<Key,std::vector<int>> targets;
            const auto directory=std::filesystem::path(RandomMapGenerator::s_gameIniDir);
            const auto enumerate=[&](const wchar_t* name,auto visit) {
                const auto ini=directory/name;int base=0;
                for(int set=0;set<1000;++set) {
                    wchar_t section[32]={},file[128]={};swprintf_s(section,L"TileSet%04d",set);
                    const int count=GetPrivateProfileIntW(section,L"TilesInSet",0,ini.c_str());if(count<=0)continue;
                    GetPrivateProfileStringW(section,L"FileName",L"",file,128,ini.c_str());
                    std::wstring key=file;for(auto& c:key)c=static_cast<wchar_t>(towlower(c));
                    visit(Key{key,count},base);base+=count;
                }
            };
            enumerate(L"snowmd.ini",[&](const Key& key,int base){targets[key].push_back(base);});
            std::map<Key,size_t> occurrence;
            enumerate(L"temperatmd.ini",[&](const Key& key,int base){
                const auto found=targets.find(key);const size_t n=occurrence[key]++;
                if(found!=targets.end())for(int k=0;k<key.second;++k)snow[base+k]=found->second[(std::min)(n,found->second.size()-1)]+k;
            });
        }
        const auto found=snow.find(tile);return found==snow.end()?tile:found->second;
    }

    void Check(bool condition, const char* message)
    {
        if (!condition)
        {
            std::printf("FAIL: %s\n", message);
            ++failures;
        }
    }

    MapGenConfig Config(uint32_t seed, int theater = 0, int cliffDensity = 50,
                        int waterAmount = 0)
    {
        RandomMapGenerator options;
        MapGenConfig cfg{};
        cfg.landType = RmLandType::Mountainous;
        cfg.theater = theater;
        cfg.playerCount = 4;
        cfg.sizeSlider = 1;
        cfg.mapRngSeed = seed;
        cfg.roadDensity = roadDensity;
        cfg.global = options.RollGlobalOptions(seed);
        cfg.global.cliffMassifs = 5;
        cfg.global.cliffTerraces = 3;
        cfg.global.ruggedness = 60;
        cfg.global.cliffDensity = cliffDensity;
        cfg.global.waterAmount = waterAmount;
        cfg.waterAmount = waterAmount;
        return cfg;
    }

    void Prepare(RandomMapGenerator& map, uint32_t seed = 123, int theater = 0)
    {
        Check(map.GenerateMapBody(Config(seed, theater)), "map initialization");
        Check(map.shoreTileIndex_ >= 0 && map.slopeSetPiecesIndex_ >= 0,
              "theater INI and tile families available");
        LoadRampAttrs(map);
    }

    // Historical stage replays keep their original call order for frozen maps.
    static void ReplayLegacySurface(RandomMapGenerator& map)
    {
        map.PrepareLATDensities();
        map.ScatterLATBlobs();
        map.ResetLATDensityFields();
        map.ScatterRocks();
        map.AddDecorativeTerrain();
        map.GenerateOrganicHills(true);
        map.DressDecorativeTerrain();
        map.RefineCliffContours();
        map.RefineConnectedTiles(true, false, 0, true);
        map.EnsureShoreBeach();
        map.RebuildVegetation();
    }

    void MultiplayerHouseIdentifiers()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        map->LoadMultiplayerHouses();
        const auto& houses = map->multiplayerHouses_;
        Check(houses.size() > 12, "stock rules provide multiplayer countries");
        if (houses.size() <= 12)
            return;
        Check(std::string(houses[0].country) == "Americans"
              && std::string(houses[0].color) == "Gold",
              "the inline comment leaves the American country ID and its color intact");
        Check(std::string(houses[1].country) == "Alliance"
              && std::string(houses[12].country) == "Neutral",
              "country numbering is retained in the roster");
    }

    void PlannedStartingAreas()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        auto settings = map->GetSettings();
        settings.MinTiberium = settings.MaxTiberium = 2750;
        map->SetSettings(settings);
        auto cfg = Config(145,0,0);
        cfg.landType = RmLandType::Inland;
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.playerCount = 8;
        cfg.startingArea = 320;
        Check(map->GenerateMapBody(cfg),"starting area fixture initializes");
        uint32_t layoutSeed = 0;
        while (MapGenControls::StartingDistribution(8,RandomMapGenerator::CoordHash(8,0,layoutSeed ^ 0x5EA171u)%100)
            != MapGenControls::StartDistribution::Pairs) ++layoutSeed;
        map->PlanStartingDistribution(layoutSeed);
        LoadRampAttrs(*map);
        map->CreateStartingPoints();
        const auto& areas = map->GetStartingAreas();
        const auto& starts = map->GetStartingPoints();
        Check(areas.size() == 8 && starts.size() == 8,"eight requested starting areas are planned");
        if (areas.size() != 8) return;
        std::set<XY> allotted;
        constexpr XY neighbors[] = {{1,0},{-1,0},{0,1},{0,-1}};
        for (size_t i = 0; i < areas.size(); ++i) {
            const auto& area = areas[i];
            Check(area.size() == 320,"every area has the exact requested size");
            const XY origin{starts[i].coords.X,starts[i].coords.Y};
            std::set<XY> waiting(area.begin(),area.end());
            std::vector<XY> connected{origin};
            waiting.erase(origin);
            for (size_t cell = 0; cell < connected.size(); ++cell) for (const auto d : neighbors) {
                const XY next{connected[cell].first+d.first,connected[cell].second+d.second};
                if (waiting.erase(next)) connected.push_back(next);
            }
            Check(waiting.empty() && connected.size() == area.size(),"starting area is one connected floor around its waypoint");
            for (const auto at : area)
                Check(allotted.insert(at).second && map->IsStartClearArea(at.first,at.second),
                    "starting areas are individually reserved and never overlap");
        }
        map->AddTiberium();
        const auto budget = map->GetStartingResourceBudget();
        std::vector<Issue> issues;
        map->AuditResources(map->CaptureTerrainConnections(),issues);
        const auto wild = map->GetWildResourceBudget();
        Check(issues.empty() && budget[1] > 0 && budget[3] > 0 && budget[4] == 6
              && wild[1] > 0 && wild[3] > 0 && wild[4] > 1,
              "maximum density gives each player six base pillars and a fair budget of wild ore, gems and pillars");
        const auto value = [&](const auto& stocks) {
            return stocks[1]*settings.OreValuePerUnit+stocks[3]*settings.GemValuePerUnit;
        };
        Check(value(wild) >= value(budget) && value(wild) <= 3*value(budget),
            "the outdoor value of an eight-player map is within one and three base values");
        // A disconnected ore speck still gets caught even if it has the
        // correct edge concentration and a valid economic owner.
        auto scene = map->CaptureTerrainConnections();
        const auto isolated = std::find_if(scene.cells.begin(),scene.cells.end(),[&](const auto& entry) {
            const auto at = entry.first;
            if (map->IsStartClearArea(at.first,at.second) || entry.second.overlay >= 0) return false;
            for (int y = -1; y <= 1; ++y) for (int x = -1; x <= 1; ++x) {
                const auto peer = scene.cells.find({at.first+x,at.second+y});
                if (peer != scene.cells.end() && peer->second.overlay >= 0) return false;
            }
            return true;
        });
        Check(isolated != scene.cells.end(),"the ore fixture has room for a deliberately undersized field");
        if (isolated != scene.cells.end()) {
            const auto at = isolated->first;
            auto* cell = map->GetCellAt(at.first,at.second);
            const int index = at.first+map->size_.workSide*at.second;
            cell->OverlayTypeIndex = isolated->second.overlay = 102;
            map->resourceOwners_[index] = 1;
            std::vector<Issue> oreIssues;
            map->AuditResources(scene,oreIssues);
            Check(std::any_of(oreIssues.begin(),oreIssues.end(),[](const Issue& issue) {
                return issue.code == "wild_ore_field_value";
            }),"the final audit rejects an ore field below forty percent of its owner's main mine");
            cell->OverlayTypeIndex = -1;
            map->resourceOwners_[index] = 0;
        }
        const auto& teams = map->GetStartingTeams();
        Check(teams.size() == 8 && std::all_of(teams.begin(),teams.end(),[&](uint8_t id) {
            return id >= 1 && id <= 4 && std::count(teams.begin(),teams.end(),id) == 2;
        }),"the pair draw assigns four balanced teams before mining and routes are planned");
        auto severed = map->CaptureTerrainConnections();
        const auto start = starts.front().coords;
        for (const XY d : neighbors) severed.cells.erase({start.X+d.first,start.Y+d.second});
        std::vector<Issue> routeIssues;
        map->config_.connectivity = 50;
        map->AuditIslandConnections(severed,routeIssues);
        Check(routeIssues.empty(),"50 does not require a team route across separate wheel components");
        map->config_.connectivity = 51;
        map->AuditIslandConnections(severed,routeIssues);
        Check(std::any_of(routeIssues.begin(),routeIssues.end(),[](const Issue& issue) {
            return issue.code == "starting_team_link_missing";
        }),"51 catches a lost teammate route even on an inland map");

        const auto edge = areas.front().back();
        auto* corner = map->GetCellAt(edge.first,edge.second);
        corner->SlopeIndex = 1;
        const auto broken = map->CaptureTerrainConnections();
        map->CheckStartingPointClearance(broken,map->OccupiedLandCells(broken),issues);
        Check(!issues.empty() && issues.back().code == "starting_area_clearance",
            "a slope outside the central apron violates the full area contract");

        auto coast=broken;
        auto& coastalCell=coast.cells.at(edge);
        coastalCell.ramp=0;
        coastalCell.tile=map->WaterFillTile();
        Check(!map->IsBuildableStartingSurface(coast,coastalCell),"ordinary water cannot count toward the configured area");
        const auto beach=std::find_if(coast.shapes.begin(),coast.shapes.end(),[](const auto& art) {
            return art.second.kind==Kind::Shore && std::any_of(art.second.frames.begin(),art.second.frames.end(),
                [](const Frame& frame) { return frame.terrain==14 && !frame.ramp; });
        });
        Check(beach!=coast.shapes.end(),"the starting-area test has a native shore image with beach");
        if (beach!=coast.shapes.end()) {
            coastalCell.tile=beach->first;
            coastalCell.sub=std::find_if(beach->second.frames.begin(),beach->second.frames.end(),
                [](const Frame& frame) { return frame.terrain==14 && !frame.ramp; })->sub;
            issues.clear();
            map->CheckStartingPointClearance(coast,map->OccupiedLandCells(coast),issues);
            Check(!issues.empty() && issues.back().code=="starting_area_clearance"
                && XY{issues.back().x,issues.back().y}==edge,"the final area check excludes the dry beach frame as well");
        }

        cfg.playerCount = 0;
        Check(map->GenerateMapBody(cfg),"zero-player generation reinitializes");
        map->CreateStartingPoints();
        Check(map->GetStartingAreas().empty() && map->GetStartingPoints().empty()
            && map->GetStartingResourceBudget() == std::array<int,5>{},
            "zero players leave no area, spawn or per-player ore state");
    }

    void StartingIslandDistribution()
    {
        struct Layout {
            RmLandType land;
            uint32_t seed;
            int players;
            std::vector<int> residents;
            uint32_t retrySeed = 0;
        };
        using Land = RmLandType;
        const Layout layouts[] = {
            {Land::Archipelago,1878401910u,8,{1,1,1,1,1,1,1,1}},
            {Land::TeamContinent,1u,2,{1,1}},
            {Land::TeamContinent,2u,3,{2,1}},
            {Land::TeamContinent,1u,3,{1,1,1}},
            {Land::TeamContinent,1u,4,{2,2}},
            {Land::TeamContinent,2u,5,{3,2}},
            {Land::TeamContinent,1u,5,{2,2,1}},
            {Land::TeamContinent,2u,6,{3,3}},
            {Land::TeamContinent,1u,6,{2,2,2}},
            {Land::TeamContinent,3u,7,{4,3}},
            {Land::TeamContinent,1780111303u,7,{2,2,2,1}},
            {Land::TeamContinent,2u,8,{4,4}},
            {Land::TeamContinent,1u,8,{2,2,2,2},2u},
        };
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        for (const auto& layout : layouts) {
            const bool teamIslands = layout.land == Land::TeamContinent;
            std::printf("starting islands players=%d islands=%zu seed=%u\n",
                layout.players,layout.residents.size(),layout.seed);
            auto cfg = Config(layout.retrySeed ? layout.retrySeed : layout.seed,0,100,teamIslands ? 47 : 79);
            cfg.overrideMapWidth = 80;
            cfg.overrideMapHeight = 120;
            cfg.landType = layout.land;
            cfg.playerCount = layout.players;
            cfg.connectivity = layout.retrySeed ? 64 : 49;
            const bool initialized = map->GenerateMapBody(cfg);
            Check(initialized,"starting island fixture initializes");
            if (!initialized) continue;
            map->GenerateTerrain(layout.seed);
            map->PrepareWaterShores();
            map->InitRegions();
            map->CreateStartingPoints();
            const auto& islands = map->primaryIslandIds_;
            const auto& starts = map->GetStartingPoints();
            const auto& teams = map->GetStartingTeams();
            std::map<int,int> residents;
            Check(!teamIslands || teams.size() == starts.size(),"every team-island start has a team ID");
            for (size_t i = 0; i < starts.size(); ++i) {
                const auto at = starts[i].coords;
                const auto island = map->SourceIslandAt({at.X,at.Y},0);
                ++residents[island];
                if (teamIslands && i < teams.size()) {
                    Check(teams[i] > 0 && teams[i] <= islands.size() && islands[teams[i]-1] == island,
                        "the start's team ID matches its source island");
                }
            }
            Check(!residents.count(0) && residents.size() == layout.residents.size()
                && starts.size() == static_cast<size_t>(layout.players),
                "all starts belong to the requested number of distinct source islands");
            Check(islands.size() == layout.residents.size(),"the requested primary islands fit");
            if (islands.size() == layout.residents.size())
                for (size_t i = 0; i < islands.size(); ++i)
                    Check(residents[islands[i]] == layout.residents[i],"each island carries its planned number of players");
        }
    }

    void TeamIslandChannelPlacement()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        // Raw land for exported seed 456445458, before coast and relief tiles.
        auto cfg = Config(3475368856u,0,100,47);
        cfg.global = map->RollGlobalOptions(2145004586u);
        cfg.landType = RmLandType::TeamContinent;
        cfg.overrideMapWidth = cfg.overrideMapHeight = 200;
        cfg.playerCount = 8;
        cfg.startingArea = 800;
        cfg.connectivity = 46;
        const bool initialized = map->GenerateMapBody(cfg);
        Check(initialized, "two-team channel fixture initializes");
        if (!initialized) return;
        map->GenerateTerrain();
        const auto& islands = map->primaryIslandIds_;
        Check(map->teamIslandPlayers_ == std::vector<int>{4,4} && islands.size() == 2,
            "the channel retains two separate team islands");
        if (islands.size() != 2) return;

        const int middle = map->size_.height;
        const auto channel = map->PlanTeamIslandChannel({2,5,map->size_.width,map->size_.height},true);
        Check(std::any_of(channel.banks.begin(),channel.banks.end(),[&](const auto& bank) { return bank.first > middle+12; })
            && std::any_of(channel.banks.begin(),channel.banks.end(),[&](const auto& bank) { return bank.second < middle-12; }),
            "either island can extend well across the old midpoint in different parts of the channel");
        map->PrepareWaterShores();
        const auto scene = map->CaptureTerrainConnections();
        const auto audit = MapGenConnections::Check(scene);
        double longest = 0.;
        for (const auto& run : MapGenConnections::ShoreStyleRuns(scene,audit))
            if (run.repeatedDirection && std::abs(map->ProjectPrimaryIslandCell(run.at).second-middle) <= 48)
                longest = (std::max)(longest,run.length);
        Check(longest < 26., "the traced coast near the midpoint has no long straight bank");
        std::printf("TEAM-CHANNEL longest-middle-straight=%.2f land=%d\n",longest,map->GetPrimaryIslandFootprint().cells);
    }

    void PrimaryIslandSeaMargins()
    {
        using namespace MapGenConnections;
        struct Case { RmLandType mode; size_t islands; };
        for (const auto test : {Case{RmLandType::Archipelago,4}, Case{RmLandType::Continent,1},
                               Case{RmLandType::TeamContinent,2}}) {
            auto map = std::make_unique<RandomMapGenerator>();
            LoadTheaterFixture(*map,0);
            int lowDraw = 0;
            for (const uint32_t seed : {164u,259u}) {
                auto cfg = Config(seed,0,0,0);
                cfg.landType = test.mode;
                cfg.overrideMapWidth = 100;
                cfg.overrideMapHeight = 150;
                cfg.connectivity = 11;
                cfg.startingArea = 600;
                if (!map->GenerateMapBody(cfg)) {
                    Check(false,"island margin fixture initializes");
                    continue;
                }
                map->GenerateTerrain();
                Check(map->primaryIslandIds_.size() == test.islands,"every planned main island has a source");
                int land = 0, visible = 0;
                bool respectsMargin = true;
                ForCells(*map,[&](MapCell*,int x,int y) {
                    const int margin = map->PrimaryIslandEdgeDistance({x,y});
                    visible += margin > 0;
                    if (!map->SourceIslandAt({x,y},0)) return;
                    ++land;
                    respectsMargin &= margin > map->kPrimaryIslandEdgeLimit;
                });
                const auto& footprint = map->GetPrimaryIslandFootprint();
                Check(land == footprint.cells && visible == footprint.visibleCells,"coverage counts the actual main island footprints");
                Check(land*100 >= visible*35 && land*100 <= visible*55,"main island coverage stays within 35 to 55 percent");
                if (!lowDraw) lowDraw = land;
                else Check(land >= lowDraw+visible/10,"different seeds produce different actual land coverage in each mode");
                Check(respectsMargin,"main island growth and additions stay beyond the extra three-cell margin");

                const auto scene = map->CaptureTerrainConnections();
                const auto sea = LabelWaterSurface(scene,scene.baseLevel);
                std::set<int> perimeter;
                bool reserved = true;
                for (size_t i = 0; i < sea.size(); ++i) {
                    const auto& entry = scene.cells.begin()[i];
                    const int distance = map->PrimaryIslandEdgeDistance(entry.first);
                    if (distance <= 0 || distance > 2*map->kPrimaryIslandEdgeInset) continue;
                    reserved &= entry.second.reservedSeaLane;
                    perimeter.insert(sea[i]);
                }
                Check(perimeter.size() == 1 && *perimeter.begin() != 0,"one water component reaches the entire playable perimeter");
                Check(reserved,"later native fits inherit the playable perimeter's sea lane");
            }
        }
    }

    void PrimaryIslandRiverFootprint()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        auto cfg = Config(259,0,0,0);
        cfg.landType = RmLandType::Continent;
        cfg.overrideMapWidth = 100;
        cfg.overrideMapHeight = 150;
        cfg.startingArea = 240;
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"dry mainland fixture initializes");
            return;
        }
        map->GenerateTerrain();
        const auto dry = map->GetPrimaryIslandFootprint();
        cfg.waterAmount = cfg.global.waterAmount = 65;
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"river mainland fixture initializes");
            return;
        }
        map->GenerateTerrain();
        const auto wet = map->GetPrimaryIslandFootprint();
        int carved = 0;
        ForCells(*map,[&](MapCell* cell,int x,int y) {
            const int at = x + map->size_.workSide*y;
            carved += !map->riverChannelMask_.empty() && map->riverChannelMask_[at]
                && map->SourceIslandAt({x,y},0) && map->IsRiverFallWater(cell);
        });
        Check(carved > 0,"the wet sample cuts an actual river through the main island");
        Check(wet.targetCells == dry.targetCells && wet.cells == dry.cells,"carving river water keeps those cells in the same primary footprint");
    }

    void BoundaryRiverTributaries()
    {
        using MapGenConnections::XY;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map, 0);
        auto cfg = Config(319, 0, 0, 45);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 200;
        if (!map->GenerateMapBody(cfg)) {
            Check(false, "boundary tributary fixture initializes");
            return;
        }
        const int middle = map->size_.mapWidth;
        map->genCode_ = 1;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            if (std::abs(x - middle) <= 3) {
                cell->IsoTileTypeIndex = map->WaterFillTile();
                cell->Height = 0;
                map->WorkAt(x, y).data[14] = map->genCode_;
            }
        });
        std::vector<XY> trunk;
        for (int y = 0; y < map->size_.workSide; ++y)
            if (map->CellExists(middle, y)) trunk.emplace_back(middle, y);
        std::vector<std::vector<XY>> branches;
        map->CarveRiverTributaries(trunk, 8, 1600, 2, {-1, -1}, branches);
        Check(!branches.empty() && branches.size() <= 2, "a roomy trunk accepts one or two bounded courses");
        for (const auto& branch : branches) {
            const auto inlet = branch.front(), joint = branch.back();
            const int x = inlet.first, y = inlet.second;
            const bool edge = !map->CellExists(x - 1, y) || !map->CellExists(x + 1, y)
                || !map->CellExists(x, y - 1) || !map->CellExists(x, y + 1);
            Check(edge && map->CellExists(x, y), "the complete branch starts on the physical map boundary");
            Check(std::find(trunk.begin(), trunk.end(), joint) != trunk.end(),
                "the complete branch ends at one of the trunk's stations");
            Check(std::hypot(inlet.first - joint.first, inlet.second - joint.second) >= 65,
                "a large-map tributary reaches across a sizeable catchment");
        }
        const bool fitted = map->BuildWaterShore(map->genCode_, 0, true)
            && map->ExpandWaterBody(map->genCode_, 1, 0, 0, 512, 512, 0, 0)
            && map->ExpandWaterBody(map->genCode_, 2, 0, 0, 512, 512, 0, 0);
        Check(fitted && map->RiverTributariesIntact(branches),
            "native shore placement preserves each boundary-to-trunk water course");
    }

    void NativeShoreSilhouette()
    {
        using XY = MapGenConnections::XY;
        std::vector<XY> dry;
        // These masks are the final dry TMP frames from seed 2550711517.
        // Translate away from (0,0) to exercise map coordinates as well.
        const auto load = [&](std::initializer_list<const char*> rows) {
            dry.clear();
            int y = 0;
            for (const char* row : rows) {
                for (int x = 0; row[x]; ++x)
                    if (row[x]=='#') dry.emplace_back(58+x,209+y);
                ++y;
            }
        };
        load({"############","############","...#########","...#########","...#########"});
        Check(MapGenLandformOutline::FitsTwoRectangles(dry,58,209,12,5),
            "the frozen 51-cell shore is exactly two rectangles");
        dry.emplace_back(59,211);
        Check(!MapGenLandformOutline::FitsTwoRectangles(dry,58,209,12,5)
            && MapGenLandformOutline::FitsTwoRectangles(dry,58,209,12,5,1),
            "a one-cell spur changes exact coverage but keeps the simple silhouette");
        load({"....##..","....####","....####","..######","..######","####..##","####....","##......"});
        Check(!MapGenLandformOutline::FitsTwoRectangles(dry,58,209,8,8,2),
            "the 34-cell replacement shore keeps distinct bends at map scale");
    }

    void CheckShoreIslandOutlines(const RandomMapGenerator& map, const MapGenConnections::Snapshot& scene, int expected)
    {
        using namespace MapGenConnections;
        if (map.decorativeTerrain_.empty()) {
            Check(expected == 0,"the expected decorative shore footprints were placed");
            return;
        }
        std::set<XY> dry;
        for (const auto& [at, cell] : scene.cells) {
            const int slot = at.first+map.size_.workSide*at.second;
            if ((map.decorativeTerrain_[slot] & 3) == 3 && IsDryIslandCell(scene,cell)) dry.insert(at);
        }
        int islands = 0;
        while (!dry.empty()) {
            const auto first = *dry.begin();
            dry.erase(dry.begin());
            std::vector<XY> island{first};
            XY low = first, high = first;
            for (size_t i = 0; i < island.size(); ++i) {
                const auto [x,y] = island[i];
                low = {(std::min)(low.first,x),(std::min)(low.second,y)};
                high = {(std::max)(high.first,x),(std::max)(high.second,y)};
                for (const auto at : {XY{x+1,y},XY{x-1,y},XY{x,y+1},XY{x,y-1}})
                    if (dry.erase(at)) island.push_back(at);
            }
            ++islands;
            const int width = high.first-low.first+1, height = high.second-low.second+1;
            if (island.size() >= 12)
                Check(!MapGenLandformOutline::FitsTwoRectangles(island,low.first,low.second,width,height,static_cast<int>(island.size()/16)),
                    "two rectangles cannot cover almost the entire decorative dry shore");
            if (island.size() != static_cast<size_t>(width*height)) continue;
            constexpr int corner[2][2] = {{23,15},{31,7}};
            Check(width == 2 && height == 2 && std::all_of(island.begin(),island.end(),[&](XY at) {
                const auto shape = scene.shapes.find(scene.cells.at(at).tile);
                const int slot = corner[at.second-low.second][at.first-low.first];
                return shape != scene.shapes.end() && shape->second.kind == Kind::Shore
                    && (shape->second.slot == slot || shape->second.slot == slot+1);
            }),"the only rectangular decorative shore is the four-corner island");
        }
        Check(islands == expected,"each decorative shore has one connected dry footprint");
    }

    void TechBuildingBalance()
    {
        using namespace MapGenConnections;
        const std::map<std::string, int> expectedScores{
            {"CAMACH", 10}, {"CAOUTP", 3}, {"CATHOSP", 8}, {"CAAIRP", 6},
            {"CAOILD", 6}, {"CASLAB", 8}, {"CAPOWR", 4}
        };
        const auto sample = [&](int width, int height, uint32_t seed, const std::vector<XY>& offsets,
            const std::vector<uint8_t>& teams, bool expectShared, bool oneFoundation = false,
            const char* onlyType = nullptr) {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(seed, 0, 0);
            cfg.landType = RmLandType::Inland;
            cfg.overrideMapWidth = width;
            cfg.overrideMapHeight = height;
            cfg.playerCount = static_cast<int>(offsets.size());
            cfg.global.seed04C = 0;
            LoadTheaterFixture(*map, 0);
            if (!map->GenerateMapBody(cfg)) {
                Check(false, "tech balance fixture initializes");
                return size_t{0};
            }

            std::map<std::string, int> catalogue;
            for (const auto& type : map->neutralTechBuildings_) {
                catalogue.emplace(type.name, type.score);
                if (std::string_view(type.name) == "CASLAB")
                    Check(type.width == 3 && type.height == 3, "the secret lab reserves its full foundation");
            }
            Check(catalogue == expectedScores && map->neutralTechBuildings_.size() == expectedScores.size(),
                "the stock rules supply all seven correctly scored technology buildings");
            if (onlyType) {
                auto& buildings = map->neutralTechBuildings_;
                buildings.erase(std::remove_if(buildings.begin(), buildings.end(), [=](const auto& building) {
                    return std::string_view(building.name) != onlyType;
                }), buildings.end());
            }

            const int middle = (width + height) / 2;
            std::map<int, unsigned> groups;
            for (int p = 0; p < cfg.playerCount; ++p) {
                const auto [dx, dy] = offsets[p];
                map->startingPoints_.emplace_back(p,
                    CellStruct{static_cast<int16_t>(middle + dx), static_cast<int16_t>(middle + dy)});
                groups[teams.empty() ? p : teams[p]] |= 1u << p;
            }
            map->startingTeams_ = teams;
            map->RecalculateCellAttributes();
            if (oneFoundation) {
                ForCells(*map, [&](MapCell*, int x, int y) {
                    if (x < middle - 1 || x > middle || y < middle - 1 || y > middle)
                        map->WorkAt(x, y).Byte(69) = 1;
                });
            }
            map->AddTechBuildings();
            if (oneFoundation) Check(map->GetStructures().size() == 1,
                "a shared building fits when only one foundation is available");

            std::vector<int> points(offsets.size());
            std::vector<int> counts(groups.size());
            std::vector<std::set<std::string_view>> creditedTypes(offsets.size());
            bool shared = false;
            for (const auto& building : map->GetStructures()) {
                const auto score = expectedScores.find(building.typeName);
                const int owners = static_cast<int>(std::bitset<8>{building.techPlayers}.count());
                Check(owners > 0 && score != expectedScores.end() && std::string_view(building.houseName) == "Neutral House",
                    "each technology building is neutral and assigned to eligible starters");
                if (!owners || score == expectedScores.end()) continue;
                shared |= owners > 1;
                for (size_t p = 0; p < points.size(); ++p) if (building.techPlayers & (1u << p)) {
                    points[p] += 840 * score->second / owners;
                    const std::string_view name(building.typeName);
                    if (name == "CASLAB" || name == "CAAIRP" || name == "CAMACH" || name == "CATHOSP")
                        Check(creditedTypes[p].insert(name).second, "each credited player gets at most one building of each capped type");
                }
                size_t index = 0;
                for (const auto& group : groups) {
                    if (building.techPlayers & group.second) ++counts[index];
                    ++index;
                }
            }
            if (expectShared) Check(shared, "players with comparable ground routes can contest one building");
            const auto [lowest, highest] = std::minmax_element(points.begin(), points.end());
            Check(*lowest > 0 && 100 * *highest <= 130 * *lowest,
                "each player's points are positive and at most 30 percent above the lowest score");
            Check(counts.front() > 0 && std::all_of(counts.begin(), counts.end(),
                [&](int count) { return count == counts.front(); }), "all groups have equal access counts");
            const auto scene = map->CaptureTerrainConnections();
            std::vector<Issue> issues;
            map->CheckTechAccess(scene, map->OccupiedLandCells(scene), issues);
            Check(issues.empty(), "the completed placement leaves wheel access to neutral tech");
            return map->GetStructures().size();
        };

        const std::vector<XY> duel{{-15, -15}, {15, 15}};
        const auto smallMapCount = sample(74, 92, 2, duel, {}, true);
        const auto largeMapCount = sample(140, 170, 2, duel, {}, false);
        Check(largeMapCount > smallMapCount, "the same duel can place more technology on a larger map");
        sample(74, 92, 1, duel, {}, true, true);
        sample(80, 100, 1, {{-18, -18}, {14, -17}, {-12, 15}, {18, 18}, {15, -4}},
            {1, 1, 1, 2, 2}, false);
        const auto cappedCount = sample(140, 170, 2, duel, {}, false, false, "CAMACH");
        Check(cappedCount > 0 && cappedCount <= duel.size(),
            "an increased map quota cannot duplicate the only capped building available to each player");
    }

    void OffshoreTechDistance()
    {
        using MapGenConnections::XY;
        const auto place = [&](const std::vector<XY>& offsets, const std::vector<uint8_t>& teams,
            bool mainland, unsigned expectedOwners, int expectedQuota = 1) {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(2, 0, 0);
            cfg.landType = RmLandType::Continent;
            cfg.overrideMapWidth = 80;
            cfg.overrideMapHeight = 120;
            cfg.playerCount = static_cast<int>(offsets.size());
            LoadTheaterFixture(*map, 0);
            const bool initialized = map->GenerateMapBody(cfg);
            Check(initialized, "offshore distance fixture initializes");
            if (!initialized) return;

            constexpr int middle = 100;
            std::map<int, unsigned> groups;
            for (int p = 0; p < cfg.playerCount; ++p) {
                const auto [dx, dy] = offsets[p];
                map->startingPoints_.emplace_back(p,
                    CellStruct{static_cast<int16_t>(middle + dx), static_cast<int16_t>(middle + dy)});
                groups[teams.empty() ? p : teams[p]] |= 1u << p;
            }
            map->startingTeams_ = teams;
            if (!mainland) ForCells(*map, [&](MapCell*, int x, int y) { map->WorkAt(x, y).Byte(69) = 1; });
            for (int y = middle; y <= middle + 1; ++y)
                for (int x = middle; x <= middle + 1; ++x)
                    map->offshoreIslandFloors_.emplace(XY{x, y}, 1);
            map->RecalculateCellAttributes();
            map->AddTechBuildings();

            const auto& buildings = map->GetStructures();
            if (!expectedOwners) {
                Check(buildings.empty(), "an isolated allocation cannot strand the farther starter without points");
                return;
            }
            const auto island = std::find_if(buildings.begin(), buildings.end(), [middle](const auto& building) {
                return building.coords.X == middle && building.coords.Y == middle;
            });
            Check(island != buildings.end() && island->techPlayers == expectedOwners,
                "the offshore building credits only the nearest players with comparable straight-line distances");

            for (const auto& group : groups) {
                const int count = static_cast<int>(std::count_if(buildings.begin(), buildings.end(), [&](const auto& building) {
                    return (building.techPlayers & group.second) != 0;
                }));
                Check(count == expectedQuota, "an offshore building takes one slot per participating group");
            }
            std::vector<int> points(offsets.size());
            for (const auto& building : buildings) {
                const auto type = std::find_if(map->neutralTechBuildings_.begin(), map->neutralTechBuildings_.end(),
                    [&](const auto& entry) { return std::string_view(entry.name) == building.typeName; });
                const int owners = static_cast<int>(std::bitset<8>{building.techPlayers}.count());
                Check(type != map->neutralTechBuildings_.end() && owners > 0, "every planned building has a credited score");
                if (type == map->neutralTechBuildings_.end() || !owners) continue;
                for (size_t p = 0; p < points.size(); ++p)
                    if (building.techPlayers & (1u << p)) points[p] += 840 * type->score / owners;
            }
            const auto [lowest, highest] = std::minmax_element(points.begin(), points.end());
            Check(*lowest > 0 && 100 * *highest <= 130 * *lowest, "the full plan balances island and mainland points");
        };
        place({{-20, 0}, {15, 15}}, {}, false, 3); // Same Euclidean distance, different grid distances.
        place({{-28, 0}, {15, 15}}, {}, false, 0); // No alternative for the farther player.
        place({{-28, 0}, {15, 15}}, {}, true, 2);  // Same grid distance, Euclidean gap exceeds 30%.
        place({{-40, 0}, {21, 21}}, {}, true, 2);  // Same grid distance, Euclidean gap exceeds eight cells.
        place({{-20, 0}, {15, 15}, {-40, 20}}, {}, true, 3);
        place({{-20, 0}, {15, 15}, {-40, 20}, {40, -20}}, {1, 1, 2, 2}, true, 3, 3);
    }

    void OffshoreIslandContent()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        auto settings = map->GetSettings();
        settings.MinTiberium = settings.MaxTiberium = 900;
        map->SetSettings(settings);
        auto cfg = Config(3141995416u,0,0,3);
        cfg.landType = RmLandType::Continent;
        cfg.overrideMapWidth = 100;
        cfg.overrideMapHeight = 150;
        cfg.connectivity = 11;
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"offshore content fixture initializes");
            return;
        }
        map->GenerateTerrain();
        const int primaryCells = map->GetPrimaryIslandFootprint().cells;
        map->InitRegions();
        map->CreateStartingPoints();
        Check(map->GetStartingPoints().size() == 4,"offshore fixtures keep all mainland starts");
        Check(map->PlaceNativeIslands(3,false,true) == 3,"normal islands can be placed with cliffs disabled");
        Check(map->GetPrimaryIslandFootprint().cells == primaryCells,"offshore decorations leave the primary footprint count intact");
        map->RecalculateCellAttributes();

        const auto oil = std::find_if(map->neutralTechBuildings_.begin(),map->neutralTechBuildings_.end(),
            [](const NeutralTechBuilding& tech) { return std::string_view(tech.name) == "CAOILD"; });
        if (oil == map->neutralTechBuildings_.end()) {
            Check(false,"the normal tech catalogue contains the oil derrick");
            return;
        }
        const auto tech = *oil;
        map->neutralTechBuildings_ = {tech};
        const bool hasFoundation = std::any_of(map->offshoreIslandFloors_.begin(),map->offshoreIslandFloors_.end(),
            [&](const auto& floor) {
                const auto& [at, island] = floor;
                const CellStruct base{static_cast<int16_t>(at.first), static_cast<int16_t>(at.second)};
                return map->FoundationFitsAt(base, map->CellAt(base.X, base.Y)->Level, tech.width, tech.height, island);
        });
        if (!hasFoundation) {
            WriteConnectionState(*map,"MapGenerator/Release/TerrainQuality/offshore-foundation-rejected.state");
            std::printf("OFFSHORE-FLOOR registered=%zu foundation=%dx%d\n",
                map->offshoreIslandFloors_.size(),tech.width,tech.height);
        }
        Check(hasFoundation,"a flat island interior accepts an entire tech foundation");
        map->AddTechBuildings();

        const auto beforeResources = map->CaptureTerrainConnections();
        CheckShoreIslandOutlines(*map,beforeResources,3);
        const auto beforeObjects = map->terrainObjects_;
        map->AddTiberium();
        std::set<int> islands;
        std::map<int,std::vector<XY>> gemPatches;
        for (const auto& [at, island] : map->offshoreIslandFloors_) {
            islands.insert(island);
            const auto* cell = map->GetCellAt(at.first,at.second);
            if (MapGenOre::OverlayKind(cell->OverlayTypeIndex) != MapGenOre::Kind::Gems) continue;
            gemPatches[island].push_back(at);
            Check(!(cell->AltFlags & AltCellFlags_ContainsBuilding)
                && !map->resourceOwners_[at.first+map->size_.workSide*at.second],
                "offshore gems are unowned and clear of foundations");
        }
        Check(!gemPatches.empty() && gemPatches.size() < islands.size(),"decorative islands can have a gem deposit or stay empty");
        for (const auto& [island, patch] : gemPatches)
            Check(patch.size() >= 4,"offshore gem fields have at least four cells");
        const auto scene = map->CaptureTerrainConnections();
        std::vector<Issue> issues;
        map->AuditResources(scene,issues);
        Check(issues.empty() && MapGenConnections::Check(scene).HardErrors() == 0,
            "all terrain connections and resource rules hold after offshore placement");

        if (gemPatches.empty() || gemPatches.begin()->second.size() < 4) return;
        const auto& [island, patch] = *gemPatches.begin();
        std::set<XY> cramped{patch.front()};
        while (cramped.size() < 3) {
            const auto next = std::find_if(patch.begin(),patch.end(),[&](XY at) {
                return !cramped.count(at) && std::any_of(cramped.begin(),cramped.end(),[&](XY prior) {
                    return std::abs(at.first-prior.first)+std::abs(at.second-prior.second) == 1;
                });
            });
            if (next == patch.end()) break;
            cramped.insert(*next);
        }
        Check(cramped.size() == 3,"the same eligible island can be reduced to three connected gem sites");
        for (const auto& [at, cell] : beforeResources.cells) {
            auto* restored = map->GetCellAt(at.first,at.second);
            restored->OverlayTypeIndex = cell.overlay;
            restored->OverlayData = cell.overlayData;
        }
        map->terrainObjects_ = beforeObjects;
        map->resourceApproaches_.clear();
        for (auto it = map->offshoreIslandFloors_.begin(); it != map->offshoreIslandFloors_.end();) {
            if (it->second == island && !cramped.count(it->first))
                it = map->offshoreIslandFloors_.erase(it);
            else ++it;
        }
        map->AddTiberium();
        Check(std::none_of(patch.begin(),patch.end(),[&](XY at) {
            return MapGenOre::OverlayKind(map->GetCellAt(at.first,at.second)->OverlayTypeIndex) == MapGenOre::Kind::Gems;
        }),"an island selected for gems stays empty if only three cells can fit");
    }

    MapGenConfig ArchipelagoReviewConfig(RandomMapGenerator& map, uint32_t globalSeed, uint32_t mapSeed,
        int players, int ore, int highways)
    {
        auto settings = map.GetSettings();
        settings.MinTiberium = settings.MaxTiberium = ore*55/2;
        settings.VegetationMinimums.assign(5,37);
        settings.VegetationMaximums.assign(5,37);
        map.SetSettings(settings);
        MapGenConfig cfg{};
        cfg.global = map.RollGlobalOptions(globalSeed);
        cfg.global.cliffDensity = 100;
        cfg.global.waterAmount = cfg.waterAmount = 31;
        cfg.mapRngSeed = mapSeed;
        cfg.randomSeed = static_cast<uint32_t>(cfg.global.seed04C);
        cfg.landType = RmLandType::Archipelago;
        cfg.timeOfDay = cfg.sizeSlider = 1;
        cfg.playerCount = players;
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.multiplayer = true;
        cfg.connectivity = 100;
        cfg.highwayDensity = highways;
        cfg.oreDensity = ore*3/100;
        cfg.SetEditorControls(83,37,false,100);
        return cfg;
    }

    void OppositeCliffStarts()
    {
        using Relief = RandomMapGenerator::IslandRelief;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);

        // Reproduce the six-player, 80 x 120 archipelago from seed 3972602258.
        const auto cfg = ArchipelagoReviewConfig(*map,618090493u,3969120994u,6,0,70);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"cliff island fixture initializes");
            return;
        }
        LoadRampAttrs(*map);
        map->GenerateTerrain();
        map->PrepareWaterShores();
        map->InitRegions();
        const bool planned = map->PlanPrimaryIslandRelief();
        Check(planned,"the selected opposing cliff pair fits");
        const auto& starts = map->GetStartingPoints();
        if (!planned || starts.size() != 6) {
            Check(starts.size() == 6,"the cliff draft preserves every starting area");
            return;
        }
        std::vector<Relief> styles;
        std::set<int> islands;
        const auto scene = map->CaptureTerrainConnections();
        std::vector<int> expansion(starts.size());
        MapGenConnections::XY expansionCell{-1,-1};
        for (const auto& entry : scene.cells) {
            const auto at = entry.first;
            if (!map->IsStartExpansionArea(at.first,at.second)) continue;
            const auto marker = map->startAreaMask_[at.first+map->size_.workSide*at.second];
            ++expansion.at(marker-map->kStartTerrainShoulder-1);
            expansionCell = at;
        }
        for (size_t i = 0; i < starts.size(); ++i) {
            const auto at = starts[i].coords;
            const int island = map->SourceIslandAt({at.X,at.Y},0);
            islands.insert(island);
            styles.push_back(map->primaryIslandRelief_.at(island));
            const auto& area = map->GetStartingAreas()[i];
            Check(area.size() == 400,"each start retains its full area");
            Check(expansion[i] == (styles.back() == Relief::Flat ? 0 : 80),
                "each cliff start reserves 80 extra cells outside its 400-cell base");
            if (styles.back() != Relief::Flat) {
                for (const auto cell : area)
                    Check(map->GetCellAt(cell.first,cell.second)->Level == map->baseLevel_+4,
                        "a cliff start places its entire area on the crest");
            }
            if (styles.back() == Relief::WaterCliffs) {
                // Count the real flat crest after the native wall and both
                // exits have been fitted, including ground outside the start.
                const auto crest = std::count_if(scene.cells.begin(),scene.cells.end(),[&](const auto& entry) {
                    const auto& cell = entry.second;
                    return map->SourceIslandAt(entry.first,0) == island && cell.level == scene.baseLevel+4
                        && !cell.ramp && !scene.shapes.count(cell.tile);
                });
                Check(crest >= 530,"the water-cliff island has room on top beyond its 400-cell start");
                const auto coast = MapGenConnections::MeasureIslandCoast(scene,{at.X,at.Y});
                Check(coast.cliffEdges*2 > coast.edges,
                    "the water-cliff island exposes more cliff than beach on its actual perimeter");
            }
        }
        Check(islands.size() == 6 && !islands.count(0),"the six starts retain distinct islands");
        for (size_t i = 0; i < styles.size()/2; ++i)
            Check((styles[i] == Relief::Flat) == (styles[i+styles.size()/2] == Relief::Flat),
                "opposite waypoint indices agree on cliff elevation");
        Check(std::count(styles.begin(),styles.end(),Relief::LandCliffs) == 1
            && std::count(styles.begin(),styles.end(),Relief::WaterCliffs) == 1,
            "the fitted pair contains one of each cliff coast");

        const auto occupied = map->OccupiedLandCells(scene);
        std::vector<MapGenConnections::Issue> issues;
        map->CheckStartingPointClearance(scene,occupied,issues);
        Check(issues.empty(),"both raised starts and their expansion pass the final land check");
        if (expansionCell.first >= 0) {
            auto blocked = scene;
            blocked.cells.at(expansionCell).ramp = 1;
            issues.clear();
            map->CheckStartingPointClearance(blocked,occupied,issues);
            Check(!issues.empty() && issues.back().code == "starting_crest_clearance"
                && MapGenConnections::XY{issues.back().x,issues.back().y} == expansionCell,
                "the final land check rejects a slope even outside the base footprint");
        }
    }

    void ArchipelagoEdgeSurvey()
    {
        // The shoulder survey of seed 1635017768 extends across the map edge.
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        auto cfg = ArchipelagoReviewConfig(*map,1844405087u,2089987646u,2,68,71);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"edge island fixture initializes");
            return;
        }
        map->GenerateTerrain();
        Check(map->primaryIslandIds_.size() == 2,"edge survey preserves both source islands");

        // Seed 2529829956 starts with a core on the minimum edge clearance.
        cfg = ArchipelagoReviewConfig(*map,3835596110u,1895655593u,5,16,48);
        cfg.overrideMapWidth = 100;
        cfg.overrideMapHeight = 150;
        cfg.startingArea = 600;
        cfg.global.cliffDensity = 25;
        cfg.global.waterAmount = cfg.waterAmount = 95;
        cfg.connectivity = 75;
        cfg.SetEditorControls(98,98,true,29);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"archipelago starting-core fixture initializes");
            return;
        }
        map->PlanStartingDistribution(cfg.mapRngSeed);
        map->GenerateTerrain(cfg.mapRngSeed);
        map->PrepareWaterShores();
        const auto starts = map->DraftStartingAreas(map->CaptureTerrainConnections());
        Check(map->primaryIslandIds_.size() == 5 && starts.areas.size() == 5
            && std::all_of(starts.areas.begin(),starts.areas.end(),[](const auto& area) { return area.size() == 600; }),
            "the edge layout fits a 600-cell starting area on each of its five islands");
    }

    void CliffIslandAreaBalance()
    {
        using namespace MapGenConnections;
        using Relief = RandomMapGenerator::IslandRelief;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        // In 3408817913 a wet island lost nearly all of its lower ground.
        const auto cfg = ArchipelagoReviewConfig(*map,3373321661u,3737112988u,2,68,71);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"island area fixture initializes");
            return;
        }
        LoadRampAttrs(*map);
        map->GenerateTerrain();
        map->PrepareWaterShores();
        map->InitRegions();
        const bool planned = map->PlanPrimaryIslandRelief();
        Check(planned,"the large paired cliff islands fit");
        if (!planned) return;

        const auto& styles = map->primaryIslandRelief_;
        const auto wet = std::find(styles.begin(),styles.end(),Relief::WaterCliffs);
        const auto dry = std::find(styles.begin(),styles.end(),Relief::LandCliffs);
        Check(wet != styles.end() && dry != styles.end(),"the large pair has both coast materials");
        if (wet == styles.end() || dry == styles.end()) return;
        const auto& sizes = map->sourceIslandSizes_;
        Check(sizes[wet-styles.begin()]*10 >= sizes[dry-styles.begin()]*7,
            "the wet island keeps a comparable land footprint");

        const auto scene = map->CaptureTerrainConnections();
        for (const auto& piece : MapGenConnections::Check(scene).pieces) {
            const auto& art = scene.shapes.at(piece.tile);
            if (art.kind != Kind::Ramp) continue;
            for (const auto& frame : art.frames)
                Check(map->IsPrimaryIslandReliefReserved(piece.x+frame.x,piece.y+frame.y),
                    "all frames of the placed island ramp remain reserved during region layout");
        }
    }

    void IslandBridgePolicies()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        map->size_.workSide = 16;
        map->sourceIslandLabels_.resize(16*16);
        const XY home{2,2}, acrossRiver{2,8}, teammate{8,2}, otherTeam{13,13};
        map->sourceIslandLabels_[2+16*2] = 1;
        map->sourceIslandLabels_[2+16*8] = 1;
        map->sourceIslandLabels_[8+16*2] = 2;
        map->sourceIslandLabels_[13+16*13] = 3;
        map->islandTeamMasks_ = {0,1,1,2};
        map->config_.landType = RmLandType::Archipelago;
        map->config_.playerCount = 4;
        map->startingDistribution_ = MapGenControls::StartDistribution::Teams;
        map->config_.highwayDensity = 100;
        map->config_.connectivity = 49;
        Check(map->AllowsIslandCrossing(home,acrossRiver) && !map->AllowsIslandCrossing(home,teammate)
            && !map->RequiresCoreHighway(), "49 allows a bridge inside its original island only");
        for (const int value : {51,79}) {
            map->config_.connectivity = value;
            Check(map->AllowsIslandCrossing(home,teammate) && !map->AllowsIslandCrossing(home,otherTeam)
                && !map->RequiresCoreHighway(), "51 through 79 only link islands that share a real team");
        }
        for (const auto land : {RmLandType::Archipelago,RmLandType::Continent,RmLandType::TeamContinent}) {
            map->config_.landType = land;
            for (const int value : {0,49,50,51,79,80,100}) {
                map->config_.connectivity = value;
                Check(!map->RequiresCoreHighway() && map->AllowsIslandCrossing(home,acrossRiver)
                    && map->AllowsIslandCrossing(home,teammate) == (value > 50)
                    && map->AllowsIslandCrossing(home,otherTeam) == (value >= 80),
                    "native road termini work at every island connectivity band while team policy still controls crossings");
            }
            bool local = false, open = false, split = false;
            for (unsigned seed = 1; seed <= 128; ++seed) {
                map->config_.mapRngSeed = seed;
                const bool leaves = map->AllowsHighwayMapExit();
                const bool divides = map->PrefersIslandHighwaySplit();
                local |= !leaves;
                open |= leaves && !divides;
                split |= divides;
                Check(!divides || leaves,"a drawn split can use the existing edge entrances");
                for (const int connectivity : {0,49,50,79,80,100}) {
                    map->config_.connectivity = connectivity;
                    for (const int density : {0,25,50,51,100}) {
                        map->config_.highwayDensity = density;
                        Check(map->AllowsHighwayMapExit() == leaves,
                            "island roads draw the same map exit at every connectivity and density");
                        Check(map->PrefersIslandHighwaySplit() == (divides && connectivity >= 80 && density > 50),
                            "the optional map division observes both thresholds independently of map exits");
                    }
                }
                map->config_.connectivity = 100;
                map->config_.highwayDensity = 100;
            }
            Check(local && open && split,"all three island modes retain local, external and through route choices");
        }
        map->config_.landType = RmLandType::Inland;
        Check(map->RequiresCoreHighway(), "high-density inland roads still require a core through route");

        Snapshot crossing;
        for (int y = 1; y <= 3; ++y) for (int x = 3; x <= 5; ++x) crossing.cells[{x,y}] = {};
        crossing.cells[{2,2}] = {0,0,4};
        crossing.cells[{6,2}] = {0,0,4};
        crossing.cells.at({4,2}).locked = true;
        auto blockedDeck = crossing;
        Check(!StageElevatedDeck(blockedDeck,{3,2},true,3,0,false),
            "a general terrain reservation still blocks a deck");
        crossing.cells.at({4,2}).reservedLandRoute = true;
        Check(StageElevatedDeck(crossing,{3,2},true,3,0,false),
            "a deck may cross an unchanged reserved wheel route below it");
        const WheelNetwork raised(crossing);
        Check(raised.Component({2,2}) == raised.Component({6,2})
            && raised.Component({4,1}) == raised.Component({4,3})
            && raised.Component({2,2}) != raised.Component({4,1}),
            "the raised deck connects both banks without merging the lower route");
        Check(raised.DeckComponent({4,2}) == raised.Component({2,2})
            && raised.DeckComponent({4,2}) != raised.Component({4,2})
            && raised.DeckComponent({2,2}) < 0,
            "a highway audit reads the raised crossing instead of the lower route at the same coordinates");

        Snapshot shallow;
        const int waterTile = 999;
        shallow.shapes[waterTile].kind = Kind::Water;
        shallow.cells[{1,2}] = {0,0,0};
        shallow.cells[{5,2}] = {0,0,0};
        for (int x = 2; x < 5; ++x)
            shallow.cells[{x,2}] = {waterTile,0,0};
        Check(WheelNetwork(shallow).Component({1,2}) != WheelNetwork(shallow).Component({5,2}),
            "open water keeps wheel regions separate");
        for (int x = 2; x < 5; ++x) shallow.cells.at({x,2}).overlay = MapGenBridgeTiles::LowOverlay(true,2,x-2,2);
        const WheelNetwork low(shallow);
        Check(low.Component({1,2}) == low.Component({5,2}),
            "a low overlay deck provides wheel access across the same water");

        Snapshot border;
        border.mapWidth = 20;
        border.localSize = {2,5,16,14};
        const XY first{15,16}, last{16,15}, outside{15,15};
        for (const auto at : {first,last,outside}) border.cells[at] = {};
        std::map<XY,Cell> paving(border.cells.begin(),border.cells.end());
        Check(!LandRouteParents(border,first).count(last) && LandTravelDistance(border,{first},{last},{},-1)<0
            && WheelNetwork(border).Component(first) != WheelNetwork(border).Component(last)
            && !GroundRouteInFootprint(border,paving,first,last,{}),
            "a route through a cell outside the LocalSize top edge does not join players");
        border.cells[{16,16}] = {};
        paving[{16,16}] = {};
        Check(LandRouteParents(border,first).count(last) && LandTravelDistance(border,{first},{last},{},-1)==2
            && WheelNetwork(border).Component(first) == WheelNetwork(border).Component(last)
            && GroundRouteInFootprint(border,paving,first,last,{})
            && !GroundRouteInFootprint(border,paving,first,last,{{16,16}}),
            "a detour inside LocalSize joins the same players in each route model");
    }

    void SharedGenerationPipeline()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(123, 0, 0);
        cfg.landType = RmLandType::Inland;
        cfg.overrideMapWidth = 40;
        cfg.overrideMapHeight = 8;
        cfg.playerCount = 0; // This small fixture exercises stage and audit order.
        cfg.SetEditorControls(0, 0, false, 0);

        struct Trace
        {
            std::vector<MapGenerationStage> stages;
            bool corruptSurface = false;
            bool corruptStructure = false;
            bool injectWater = false;
            bool inspectWater = false;
            int faultsRemaining = 0;
            int waterBeforeDecoration = 0;
            int earlyWaterVariants = 0;
            int waterAfterDecoration = 0;
            int finalWaterVariants = 0;
            int earlyNativeFrames = 0;
            int builtShoreFrames = 0;
        } trace;
        MapGenerationOptions options;
        options.context = &trace;
        options.observe = [](void* context, MapGenerationStage stage, const RandomMapGenerator& candidate)
        {
            auto& observation = *static_cast<Trace*>(context);
            observation.stages.push_back(stage);
            // Reject the chosen number of attempts after the terrain repair passes.
            const bool recoverableFault = observation.faultsRemaining && stage == MapGenerationStage::WaterDecoration;
            if (recoverableFault || (observation.corruptSurface && stage == MapGenerationStage::Surface)
                || (observation.corruptStructure && stage == MapGenerationStage::StartingContent))
            {
                const int middle = candidate.size_.mapWidth / 2 + 10;
                auto* cell = candidate.GetCellAt(middle, middle);
                cell->IsoTileTypeIndex = candidate.waterTileIndex_;
                cell->Height = 255;
                if (recoverableFault) --observation.faultsRemaining;
            }
            else if (observation.injectWater && stage == MapGenerationStage::StartingContent)
            {
                auto* cell = candidate.GetCellAt(30, 30);
                cell->IsoTileTypeIndex = candidate.waterTileIndex_ + 8;
                cell->Height = 0;
            }
            if (observation.inspectWater && stage != MapGenerationStage::Initialize
                && stage <= MapGenerationStage::WaterDecoration)
            {
                int wet = 0, variants = 0;
                CellIterator it;
                it.Reset(candidate.cellSlots_, candidate.size_.mapWidth, candidate.slotStride_);
                while (const auto* cell = it.Next()) {
                    if (stage == MapGenerationStage::Terrain || stage == MapGenerationStage::ShorePreparation) {
                        observation.earlyNativeFrames += cell->IsoTileTypeIndex != 0
                            && cell->IsoTileTypeIndex != candidate.WaterFillTile();
                    }
                    if (stage == MapGenerationStage::Regions && candidate.IsShoreTile(cell))
                        ++observation.builtShoreFrames;
                    if (!candidate.IsWaterTile(cell)) continue;
                    ++wet;
                    variants += cell->IsoTileTypeIndex != candidate.WaterFillTile() || cell->Height != 0;
                }
                if (stage == MapGenerationStage::WaterDecoration) {
                    observation.waterAfterDecoration = wet;
                    observation.finalWaterVariants = variants;
                } else {
                    observation.waterBeforeDecoration = wet;
                    observation.earlyWaterVariants += variants;
                }
            }
        };

        const auto invalid = map->GenerateMap(cfg, options);
        Check(!invalid.Succeeded() && invalid.stage == MapGenerationStage::Initialize
              && !invalid.reason.empty() && trace.stages.empty(), "invalid extent fails before generation");

        LoadTheaterFixture(*map, 0);
        cfg.overrideMapHeight = 40;
        std::vector<MapGenerationStage> stages{
            MapGenerationStage::Initialize, MapGenerationStage::Terrain,
            MapGenerationStage::ShorePreparation, MapGenerationStage::Regions,
            MapGenerationStage::StartingContent, MapGenerationStage::Hills,
            MapGenerationStage::Surface, MapGenerationStage::WaterDecoration, MapGenerationStage::FinalAudit,
            MapGenerationStage::Complete
        };
        const auto dry = map->GenerateMap(cfg, options);
        Check(dry.Succeeded() && dry.terrain == MapTerrainBranch::Dry
              && dry.audit.HardErrors() == 0 && trace.stages == stages,
              "dry generation delivers a validated map in stage order");

        trace.stages.clear();
        trace.corruptSurface = true;
        options.recoverTerrain = false;
        stages.pop_back();
        const auto rejected = map->GenerateMap(cfg, options);
        Check(!rejected.Succeeded() && rejected.stage == MapGenerationStage::FinalAudit
              && trace.stages == stages, "final audit rejects the map before completion");
        Check(rejected.audit.Count("dry_structure_changed") == 1,
              "the dry plan detects the same post-freeze structural change");
        Check(rejected.audit.Count("invalid_subframe") == 1
              && rejected.reason == "invalid_subframe at (30,30)",
              "final audit returns the hard issue and its coordinates");

        trace.stages.clear();
        trace.corruptSurface = false;
        trace.corruptStructure = true;
        stages.erase(std::find(stages.begin(), stages.end(), MapGenerationStage::Hills), stages.end());
        const auto refusedPlan = map->GenerateMap(cfg, options);
        Check(!refusedPlan.Succeeded() && refusedPlan.stage == MapGenerationStage::Hills
              && trace.stages == stages, "invalid structure stops before the surface and final-audit stages");
        Check(refusedPlan.audit.Count("invalid_subframe") == 1
              && refusedPlan.reason == "invalid_subframe at (30,30)",
              "structure rejection returns the original broken frame");
        Check(map->regions_.empty() && map->workCells_ == nullptr,
              "structure rejection releases the temporary region plan and work cells");
        const std::filesystem::path evidence("MapGenerator/Release/RefactorMilestone5/structure-validation");
        std::filesystem::create_directories(evidence);
        WriteConnectionState(*map, evidence / "rejected-structure.state");
        std::ofstream(evidence / "rejected-structure.audit.json") << refusedPlan.audit.Json();

        trace.stages.clear();
        trace.corruptStructure = false;
        trace.injectWater = true;
        const auto unexpectedWet = map->GenerateMap(cfg, options);
        Check(!unexpectedWet.Succeeded() && unexpectedWet.stage == MapGenerationStage::Hills
              && unexpectedWet.audit.Count("dry_structure_water") == 1,
              "a complete water frame in a dry request stops before the content stage");

        trace = {};
        trace.inspectWater = true;
        cfg.overrideMapWidth = cfg.overrideMapHeight = 64;
        cfg.connectivity = 0;
        cfg.global.waterAmount = cfg.waterAmount = 55;
        const auto wet = map->GenerateMap(cfg, options);
        Check(wet.Succeeded() && wet.terrain == MapTerrainBranch::InlandWater
              && trace.earlyWaterVariants == 0 && trace.waterBeforeDecoration > 0,
              "normal inland construction keeps open water in complete WaterSet 09 cells");
        Check(trace.earlyNativeFrames == 0 && trace.builtShoreFrames > 0,
              "the published water stages contain only the mask and regional construction publishes the real banks");
        Check(trace.finalWaterVariants > 0 && trace.waterAfterDecoration == trace.waterBeforeDecoration,
              "the final surface pass changes water images without changing the wet footprint");

        options.recoverTerrain = true;
        trace = {};
        trace.faultsRemaining = 1;
        const auto recovered = map->GenerateMap(cfg, options);
        Check(recovered.Succeeded() && recovered.audit.HardErrors() == 0 && recovered.terrainAttempt == 1
              && recovered.mapSeed != cfg.mapRngSeed && map->GetWaterAmount() == cfg.waterAmount,
              "the shared entry point delivers a proven alternate layout with the requested water control");

        trace = {};
        trace.inspectWater = true;
        trace.faultsRemaining = 2;
        const auto resurveyed = map->GenerateMap(cfg, options);
        Check(resurveyed.Succeeded() && resurveyed.audit.HardErrors() == 0 && resurveyed.terrainAttempt == 2
              && resurveyed.mapSeed != cfg.mapRngSeed && map->GetWaterAmount() == cfg.waterAmount
              && trace.faultsRemaining == 0 && trace.waterAfterDecoration > 0,
              "a second resurvey keeps the water control and passes the final audit after both injected faults");

        trace = {};
        cfg.overrideMapWidth = cfg.overrideMapHeight = 40;
        cfg.playerCount = 2;
        cfg.startingArea = 1600;
        cfg.global.waterAmount = cfg.waterAmount = 0;
        const auto smaller = map->GenerateMap(cfg, options);
        const int effectiveArea = map->GetEffectiveConfig().startingArea;
        const auto& fittedAreas = map->GetStartingAreas();
        Check(smaller.Succeeded() && smaller.audit.HardErrors() == 0 && smaller.terrainAttempt == 0
              && smaller.fallback.mode == MapFallbackMode::SmallerStartingArea
              && smaller.mapSeed == cfg.mapRngSeed && fittedAreas.size() == 2
              && effectiveArea >= MapGenControls::MinimumStartingArea && effectiveArea < cfg.startingArea
              && std::all_of(fittedAreas.begin(), fittedAreas.end(), [&](const auto& plot) {
                  return plot.size() == static_cast<size_t>(effectiveArea);
              }), "capacity recovery fits equal smaller bases on the original layout");

        trace = {};
        cfg.overrideMapWidth = 8;
        cfg.overrideMapHeight = 13;
        cfg.playerCount = 8;
        cfg.startingArea = 400;
        cfg.global.waterAmount = cfg.waterAmount = 0;
        options.allowFallbackResize = true;
        const auto fallback = map->GenerateMap(cfg, options);
        Check(fallback.Succeeded() && fallback.audit.HardErrors() == 0
              && fallback.fallback.mode == MapFallbackMode::Flat
              && fallback.fallback.reason.find("starting_area_capacity") != std::string::npos
              && map->GetStartingPoints().size() == 8
              && map->GetEffectiveConfig().startingArea == MapGenControls::MinimumStartingArea,
              "flat recovery keeps every player and reports the rejected starting-area request");

        std::vector<uint32_t> islandSeeds;
        options.context = &islandSeeds;
        options.observe = [](void* context, MapGenerationStage stage, const RandomMapGenerator& candidate) {
            if (stage == MapGenerationStage::Initialize)
                static_cast<std::vector<uint32_t>*>(context)->push_back(candidate.GetEffectiveConfig().mapRngSeed);
        };
        cfg.landType = RmLandType::Archipelago;
        const auto rejectedIsland = map->GenerateMap(cfg, options);
        Check(!rejectedIsland.Succeeded() && rejectedIsland.terrain == MapTerrainBranch::Ocean
            && rejectedIsland.audit.HardErrors() > 0 && rejectedIsland.fallback.mode == MapFallbackMode::None,
            "an impossible archipelago returns its island error");
        Check(islandSeeds.size() >= 3
            && std::set<uint32_t>(islandSeeds.begin(), islandSeeds.end()).size() == islandSeeds.size(),
            "archipelago recovery tries separate coastal layouts");
    }

    void DryLandRouteAnchors()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(123, 0, 0);
        cfg.overrideMapWidth = 40;
        cfg.overrideMapHeight = 40;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "dry route fixture initializes");
        LoadRampAttrs(*map);
        auto scene = map->CaptureTerrainConnections();
        scene.cells.clear();
        const int flatTile = 0;
        const int upEast = map->rampBaseIndex_;
        const auto* ramp = map->TileCellAttrAt(upEast, 0);
        Check(ramp && ramp->hasFrame && ramp->rampType == 1,
              "the fixture uses the native rising-X TMP frame");
        if (!ramp || ramp->rampType != 1) return;

        constexpr XY lower{0, 0}, upper{5, 0}, blocked{2, 0};
        scene.cells[lower] = {flatTile, 0, 0, 0};
        scene.cells[upper] = {flatTile, 0, 4, 0};
        for (int x = 1; x < 5; ++x)
            scene.cells[{x, 0}] = {upEast, 0, x - 1, ramp->rampType};
        Check(LandRouteParents(scene, lower).count(upper) == 1,
              "the original dry anchors are joined by shared vertices");
        Check(LandRouteParents(scene, lower, {blocked}).count(upper) == 0,
              "an object closing the only slope route makes the fixed upper anchor unreachable");

        auto broken = scene;
        broken.cells.at(blocked) = {flatTile, 0, 1, 0};
        Check(LandRouteParents(broken, lower).count(upper) == 0,
              "a level difference alone never creates a valid slope edge");

        auto originalSeam = scene;
        for (auto& entry : originalSeam.cells)
            entry.second.locked = entry.first != blocked;
        Issue failure;
        Check(ValidateSelectionTerrain(originalSeam, originalSeam, failure),
              "the original slope vertices match across the selection seam");
        auto changedSeam = originalSeam;
        changedSeam.cells.at(blocked) = broken.cells.at(blocked);
        Check(!ValidateSelectionTerrain(originalSeam, changedSeam, failure)
            && failure.code == "ordinary_slope_edge"
            && XY{failure.x, failure.y} == blocked,
              "selection preflight rejects a flat frame against the retained uphill edge");
        std::printf("SELECTION seam=%s at=(%d,%d)\n", failure.code.c_str(), failure.x, failure.y);

        // Shift the ramp one row and use native sloped shoulders to return
        // to the same two fixed anchors.
        for (int x = 0; x < 6; ++x)
            broken.cells[{x, 1}] = scene.cells.at({x, 0});
        Check(LandRouteParents(broken, lower, {blocked}).count(upper) == 1,
              "a differently placed legal ramp reaches both original anchors");
    }

    void WetInlandStartingRoutes()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto config = Config(123, 0, 0, 50);
        config.landType = RmLandType::Inland;
        config.playerCount = 2;
        config.overrideMapWidth = 48;
        config.overrideMapHeight = 48;
        LoadTheaterFixture(*map, 0);
        if (!map->GenerateMapBody(config))
        {
            Check(false, "wet start fixture initializes");
            return;
        }

        // The isolated ramp looks passable at the cell's datum but its high
        // edge cannot meet the flat land on the far side of the water.
        constexpr int divide = 48;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            cell->IsoTileTypeIndex = x != divide ? 0
                : y == 48 ? map->rampBaseIndex_ : map->waterTileIndex_;
            cell->Level = 0;
            cell->Height = 0;
            cell->SlopeIndex = x == divide && y == 48 ? 1 : 0;
        });
        map->RecalculateCellAttributes();
        constexpr CellStruct left{34, 52}, right{65, 52};
        map->startingPoints_.emplace_back(0, left);
        map->startingPoints_.emplace_back(1, right);
        const auto scene = map->CaptureTerrainConnections();
        Check(LandRouteParents(scene, {left.X, left.Y}).count({right.X, right.Y}) == 0,
              "the old anchors cannot walk across the raised ramp edge");
        const bool selected = map->RelocateStartingPointsLandConnected(2);
        Check(selected, "two legal starts fit on the same side");
        if (!selected) return;
        const auto& first = map->startingPoints_[0].coords;
        const auto& second = map->startingPoints_[1].coords;
        Check(LandRouteParents(scene, {first.X, first.Y}).count({second.X, second.Y}) == 1,
              "wet inland start selection follows real tile edges");

        auto planned = map->CaptureTerrainConnections();
        const XY corner{first.X + 3, first.Y + 3};
        Check(planned.cells.at(corner).locked, "the far corner of the starting area is reserved");
        std::vector<Issue> issues;
        map->CheckStartingPointClearance(planned, {}, issues);
        Check(issues.empty(), "both selected starting areas are clear");
        planned.cells.at(corner).level += 4;
        map->CheckStartingPointClearance(planned, {}, issues);
        Check(issues.size() == 1 && issues.front().code == "starting_point_clearance"
            && issues.front().x == corner.first && issues.front().y == corner.second,
              "the final audit identifies a raised tile in the reserved corner");

        // Region assembly may already have built a repair hut on perfectly
        // level ground. Reject that corner when choosing the spawn.
        const CellStruct previous = first;
        map->CreateNeutralBridgeRepairHut({static_cast<int16_t>(corner.first), static_cast<int16_t>(corner.second)});
        const auto withHut = map->CaptureTerrainConnections();
        const auto occupied = map->OccupiedLandCells(withHut);
        XY obstruction;
        Check(!map->HasClearStartingFootprint(withHut, occupied, previous, &obstruction) && obstruction == corner,
              "a repair hut blocks the complete starting footprint, including its far corner");
        Check(map->RelocateStartingPointsLandConnected(2), "two starts still fit alongside the repair hut");
        issues.clear();
        map->CheckStartingPointClearance(withHut, occupied, issues);
        Check(issues.empty(), "starting point relocation keeps the repair hut outside both deployment areas");
    }

    void RegionPlanningLifetime()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map, 0);
        auto config = Config(123, 0, 0);
        config.landType = RmLandType::Inland;
        config.overrideMapWidth = 40;
        config.overrideMapHeight = 40;
        config.SetEditorControls(0, 0, false, 0);

        Check(map->GenerateMapBody(config), "first request initializes");
        map->InitRegions();
        map->MakeRegions();
        map->RecalculateCellAttributes();
        map->CreateStartingPoints();
        const auto regions = map->regions_;
        Check(!regions.empty(), "resource placement has a live region plan");
        map->AddTiberium();
        Check(map->regions_ == regions, "resource placement leaves the region plan available");
        map->FinishRegionPlanning();
        Check(map->regions_.empty() && map->regionIdCounter_ == 0,
              "the generation boundary releases its region plan");
        Check(std::all_of(map->workCells_, map->workCells_ + map->GetWorkCellCount(),
                          [](const WorkCell& cell) { return cell.data[14] == -1 && cell.data[15] == -1; }),
              "regional work marks expire with the plan");

        // Retain output and reservations from the first request until the second starts.
        map->terrainObjects_.emplace_back(CellStruct{30, 30}, "TREE01");
        map->structures_.emplace_back(CellStruct{30, 31}, "CABHUT", "Neutral House", 0);
        map->plannedCliffExits_.push_back({30, 30});
        map->riverCourses_.push_back({{{30, 29}, {30, 30}}, {}});

        const auto cleanAtInitialization = [](void* context, MapGenerationStage stage,
                                              const RandomMapGenerator& candidate) {
            if (stage == MapGenerationStage::Initialize)
                *static_cast<bool*>(context) = candidate.GetTerrainObjects().empty()
                    && candidate.GetStructures().empty() && candidate.plannedCliffExits_.empty()
                    && candidate.riverCourses_.empty() && candidate.startingPoints_.empty()
                    && candidate.GetTerrainAuditStats().connectionHardErrors == 0;
        };
        bool clean = false;
        config.mapRngSeed = 456;
        config.overrideMapWidth = 44;
        const auto generation = map->GenerateMap(config, {nullptr, cleanAtInitialization, &clean});
        Check(clean, "the next request starts with fresh output and reservations");
        Check(generation.Succeeded() && map->regions_.empty(),
              "a different request succeeds and releases its own plan");
    }

    template<class F> void ForCells(RandomMapGenerator& map, F fn)
    {
        CellIterator it;
        it.Reset(map.cellSlots_, map.size_.mapWidth, map.slotStride_);
        while (MapCell* c = it.Next())
            fn(c, static_cast<int16_t>(c->MapCoords & 0xffff),
               static_cast<int>(static_cast<uint32_t>(c->MapCoords) >> 16));
    }

    void CheckHeightRange(RandomMapGenerator& map)
    {
        int lowest = 1000, highest = -1;
        ForCells(map, [&](MapCell* c, int, int) {
            lowest = (std::min)(lowest, c->Level);
            highest = (std::max)(highest, c->Level);
            if (c->SlopeIndex != 0)
                Check(c->Level + (c->SlopeIndex >= 13 && c->SlopeIndex <= 16 ? 2 : 1)
                      <= RandomMapGenerator::kMaxTerrainLevel, "highest slope corner remains at most twelve");
        });
        Check(lowest >= 0 && highest <= RandomMapGenerator::kMaxTerrainLevel,
              "all terrain levels lie in zero through twelve");
    }

    uint64_t Fingerprint(RandomMapGenerator& map)
    {
        uint64_t hash = 14695981039346656037ULL;
        ForCells(map, [&](MapCell* c, int x, int y) {
            const int values[] = { x, y, c->IsoTileTypeIndex, c->Height,
                                   c->Level, c->SlopeIndex };
            for (int v : values)
            {
                hash ^= static_cast<uint32_t>(v);
                hash *= 1099511628211ULL;
            }
        });
        return hash;
    }

    #include "CoastReachabilityTests.inl"

    int UnreachablePlateauCells(RandomMapGenerator& map,const MapGenConnections::Snapshot* source=nullptr)
    {
        static const int offsets[19][4] = {
            {0,0,0,0}, {0,1,1,0}, {0,0,1,1}, {1,0,0,1}, {1,1,0,0},
            {0,0,1,0}, {0,0,0,1}, {1,0,0,0}, {0,1,0,0},
            {0,1,1,1}, {1,0,1,1}, {1,1,0,1}, {1,1,1,0},
            {0,1,2,1}, {1,0,1,2}, {2,1,0,1}, {1,2,1,0}, {0,1,0,1}, {1,0,1,0}
        };
        const int dx[4] = { 1, 0, -1, 0 }, dy[4] = { 0, 1, 0, -1 };
        const int edgeA[4][2] = { {1,2}, {3,2}, {0,3}, {0,1} };
        const int edgeB[4][2] = { {0,3}, {0,1}, {1,2}, {3,2} };
        std::vector<uint8_t> seen(static_cast<size_t>(map.slotRows_) * map.slotStride_);
        std::vector<MapCell*> pending;
        auto traversable = [&](const MapCell* c) {
            if(!c)return false;
            if(map.IsHighWoodBridgeClearance(c->MapCoords&0xffff,static_cast<uint32_t>(c->MapCoords)>>16))return true;
            if(c->OverlayTypeIndex>=74 && c->OverlayTypeIndex<=101)return true;
            if(map.IsWaterTile(c) || c->SlopeIndex>=19 || (c->IsoTileTypeIndex>=map.shoreTileIndex_ && c->IsoTileTypeIndex<map.shoreTileIndex_+40)
                || (c->IsoTileTypeIndex>=map.waterCliffsIndex_ && c->IsoTileTypeIndex<map.waterCliffsIndex_+28))return false;
            const auto* frame=map.TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            if(map.IsBigRampPiece(c))return frame && frame->terrainType!=15;
            if(map.IsShoreTile(c))return frame && frame->terrainType==14;
            return true;
        };
        const auto localRoots=source?OriginalEnclosedCoastRoots(map,*source):std::set<MapGenConnections::XY>{};
        const auto independent=NativeIndependentWaterIslands(map);
        ForCells(map, [&](MapCell* c, int x, int y) {
            if (traversable(c) && (map.BridgeWalkLevel(c) == map.baseLevel_ || localRoots.count({x,y})) && c->SlopeIndex == 0)
            {
                seen[x + y * map.slotStride_] = 1;
                pending.push_back(c);
            }
        });
        while (!pending.empty())
        {
            MapCell* c = pending.back(); pending.pop_back();
            const int x = static_cast<int16_t>(c->MapCoords & 0xffff);
            const int y = static_cast<int>(static_cast<uint32_t>(c->MapCoords) >> 16);
            for (int d = 0; d < 4; ++d)
            {
                MapCell* n = map.GetCellAt(x + dx[d], y + dy[d]);
                if (!traversable(n)) continue;
                const size_t idx = static_cast<size_t>(y + dy[d]) * map.slotStride_ + x + dx[d];
                if (seen[idx]) continue;
                bool linked = true;
                for (int k = 0; k < 2; ++k)
                    if (map.BridgeWalkLevel(c) + offsets[c->SlopeIndex][edgeA[d][k]]
                        != map.BridgeWalkLevel(n) + offsets[n->SlopeIndex][edgeB[d][k]]) linked = false;
                if (!linked) continue;
                seen[idx] = 1; pending.push_back(n);
            }
        }
        int unreachable = 0;
        int endPieces = 0;
        ForCells(map, [&](MapCell* c, int x, int y) {
            // A new ocean island is an intentional separate land mass. It
            // does not grant reachability to any pre-existing mainland top.
            if(independent.count({x,y}))return;
            if (traversable(c) && map.BridgeWalkLevel(c) > map.baseLevel_ && c->SlopeIndex == 0
                && map.IsWithinUsableArea(CellStruct{static_cast<int16_t>(x), static_cast<int16_t>(y)}, true)
                && !seen[x + y * map.slotStride_])
            {
                if (c->IsoTileTypeIndex >= map.slopeSetPiecesIndex_
                    && c->IsoTileTypeIndex < map.slopeSetPiecesIndex_ + 10)
                    ++endPieces;
                else
                {
                    if (unreachable < 3)
                    {
                        std::printf("unreachable (%d,%d) level=%d tile=%d\n", x, y, c->Level, c->IsoTileTypeIndex);
                        for (int d = 0; d < 4; ++d)
                        {
                            const MapCell* n = map.GetCellAt(x + dx[d], y + dy[d]);
                            if (n) std::printf("  neighbor tile=%d level=%d slope=%d\n", n->IsoTileTypeIndex, n->Level, n->SlopeIndex);
                        }
                    }
                    ++unreachable;
                }
            }
        });
        std::printf("connectivity: unresolved-ramp-end-art=%d unreachable-flat=%d\n", endPieces, unreachable);
        return unreachable;
    }

    int CornerHeight(const MapCell* c, int corner)
    {
        static const int offsets[19][4] = {
            {0,0,0,0}, {0,1,1,0}, {0,0,1,1}, {1,0,0,1}, {1,1,0,0},
            {0,0,1,0}, {0,0,0,1}, {1,0,0,0}, {0,1,0,0},
            {0,1,1,1}, {1,0,1,1}, {1,1,0,1}, {1,1,1,0},
            {0,1,2,1}, {1,0,1,2}, {2,1,0,1}, {1,2,1,0}, {0,1,0,1}, {1,0,1,0}
        };
        return c->Level + (c->SlopeIndex < 19 ? offsets[c->SlopeIndex][corner] : 0);
    }

    void ActualRampJoins()
    {
        static const int corners[19][4] = {
            {0,0,0,0}, {0,1,1,0}, {0,0,1,1}, {1,0,0,1}, {1,1,0,0},
            {0,0,1,0}, {0,0,0,1}, {1,0,0,0}, {0,1,0,0},
            {0,1,1,1}, {1,0,1,1}, {1,1,0,1}, {1,1,1,0},
            {0,1,2,1}, {1,0,1,2}, {2,1,0,1}, {1,2,1,0}, {0,1,0,1}, {1,0,1,0}
        };
        const int dx[4] = {1,0,-1,0}, dy[4] = {0,1,0,-1};
        const int edgeA[4][2] = {{1,2},{3,2},{0,3},{0,1}};
        const int edgeB[4][2] = {{0,3},{0,1},{1,2},{3,2}};
        const int gx[4] = {0,1,1,0}, gy[4] = {0,0,1,1};
        for (int piece = 0; piece < 10; ++piece)
        {
            int joined = 0;
            auto source = std::make_unique<RandomMapGenerator>();
            Prepare(*source);
            const auto attrs = source->tileCellAttrs_[source->slopeSetPiecesIndex_ + piece];
            const int width = attrs[0].cellsInX, rows = attrs[0].cellsInY;
            const int ax = source->size_.mapWidth, ay = source->size_.mapHeight;
            source->PlaceWaterDetailTile(source->slopeSetPiecesIndex_ + piece, ax | (ay << 16), 0, 8);
            for (int k = 0; k < width * rows; ++k)
            {
                const MapCell* placed = source->GetCellAt(ax + k % width, ay + k / width);
                Check(attrs[k].hasFrame ? placed->IsoTileTypeIndex == source->slopeSetPiecesIndex_ + piece
                    && placed->Height == k : placed->IsoTileTypeIndex == 0 && placed->Height == 0 && placed->Level == 4,
                    "TMP offset-zero subtiles are never stamped, valid subtiles retain exact anchor and index");
            }
            Check(piece != 0 || (!attrs[0].hasFrame && !attrs[9].hasFrame), "ramp01 excludes subtiles zero and nine");
            for (int k = 0; k < width * rows; ++k)
            {
                const TileCellAttr& a = attrs[k];
                if (!a.hasFrame || a.terrainType != 13 || a.rampType >= 19) continue;
                for (int d = 0; d < 4; ++d)
                {
                    const int col = k % width, row = k / width;
                    const int nc = col + dx[d], nr = row + dy[d];
                    if (nc >= 0 && nc < width && nr >= 0 && nr < rows && attrs[nc + nr * width].hasFrame) continue;
                    const int h0 = 4 + a.heightOffset + corners[a.rampType][edgeA[d][0]];
                    const int h1 = 4 + a.heightOffset + corners[a.rampType][edgeA[d][1]];
                    if ((std::max)(h0, h1) > 10) continue;
                    auto map = std::make_unique<RandomMapGenerator>();
                    Prepare(*map);
                    ForCells(*map, [&](MapCell* c, int, int) { c->Level = h0; });
                    const int x = map->size_.mapWidth, y = map->size_.mapHeight;
                    map->PlaceWaterDetailTile(map->slopeSetPiecesIndex_ + piece, x | (y << 16), 0, 8);
                    MapCell* fixed = map->GetCellAt(x + col, y + row);
                    MapCell* neighbor = map->GetCellAt(x + nc, y + nr);
                    Check(fixed->Level == 4 + a.heightOffset && fixed->SlopeIndex == a.rampType,
                          "placed end piece uses actual TMP Z and ramp type");
                    const int tile = fixed->IsoTileTypeIndex, sub = fixed->Height;
                    map->RecalcAttributes(fixed, -1);
                    Check(fixed->IsoTileTypeIndex == tile && fixed->Height == sub && fixed->SlopeIndex == a.rampType,
                          "end piece survives real attribute recalculation");
                    map->MarkHillProtection();
                    Check(map->WorkAt(x + nc, y + nr).Byte(69) == 0 && map->CanHostSlope(static_cast<int16_t>(x + nc), static_cast<int16_t>(y + nr)),
                          "ordinary slope can touch end piece without flat apron");
                    map->BuildElevationGrid();
                    const int base = x + nc + (y + nr) * map->elevStride_;
                    for (int i = 0; i < 2; ++i)
                    {
                        const int kCorner = edgeB[d][i];
                        Check(map->elevGrid_[base + gx[kCorner] + gy[kCorner] * map->elevStride_].corner
                              == 15 * (i == 0 ? h0 : h1),
                              "shared endpoint is seeded from actual end-piece corner");
                    }
                    for (int i = 0; i < 4; ++i)
                    {
                        auto& point = map->elevGrid_[base + gx[i] + gy[i] * map->elevStride_];
                        if (i != edgeB[d][0] && i != edgeB[d][1] && !point.blocked)
                            point.corner = 15 * ((std::max)(h0, h1) + (h0 == h1 ? 1 : 0));
                        point.touched = 1;
                    }
                    neighbor->Height = 7;
                    map->FinalizeElevationSlopes();
                    Check(neighbor->SlopeIndex != 0 && neighbor->Height == 0,
                          "ordinary slope generated directly beside fixed end piece with valid sub-index");
                    for (int i = 0; i < 2; ++i)
                        Check(fixed->Level + corners[fixed->SlopeIndex][edgeA[d][i]]
                            == neighbor->Level + corners[neighbor->SlopeIndex][edgeB[d][i]],
                            "ordinary slope and actual end piece share both edge heights");
                    ++joined;
                }
            }
            Check(joined > 0, "every actual ramp end supports a direct ordinary slope join");
            std::printf("actual ramp%02d direct joins=%d\n", piece + 1, joined);
        }
    }

    void RampWriteBounds()
    {
        for (int builder : {5, 7})
        for (int fringe = 0; fringe < (builder == 7 ? 3 : 1); ++fringe)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                const bool high = builder == 7 ? cy <= y : cy >= y;
                c->Level = high ? 8 : 4;
                map->WorkAt(cx, cy).data[14] = high ? 1 : 0;
            });
            MapRegion* low = map->CreateRegionRecord(map->GetCellAt(x, y + (builder == 7 ? 1 : -1))->MapCoords);
            MapRegion* high = map->CreateRegionRecord(map->GetCellAt(x, y)->MapCoords);
            const int bx = fringe == 0 ? x + 8 : x;
            const int by = builder == 7 ? (fringe == 0 ? y + 2 : y + 8 + fringe) : y - 2;
            MapCell* platform = map->GetCellAt(bx, by);
            platform->IsoTileTypeIndex = map->slopeSetPiecesIndex_;
            platform->Height = 3;
            platform->Level = 8;
            platform->SlopeIndex = 0;
            const uint64_t before = Fingerprint(*map);
            map->StraightRampAt(high,map->GetCellAt(x,y),low->id,true);
            Check(before==Fingerprint(*map),"the native preview leaves the existing art and its surroundings intact");
            const CellStruct from{static_cast<int16_t>(builder == 7 ? x-4 : x+4), static_cast<int16_t>(builder == 7 ? y+1 : y-1)};
            const CellStruct to{static_cast<int16_t>(builder == 7 ? x+4 : x-4), from.Y};
            const int made = builder == 7 ? map->RampBuilder7(high,from,to,low->id) : map->RampBuilder5(high,from,to,low->id);
            Check(made == 0 && before == Fingerprint(*map), "builder rejects entire write footprint atomically");
            Check(platform->Level == 8 && platform->Height == 3, "ramp01 subtile three is not lowered by another ramp");
        }
    }

    void RampCornerMask()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        ForCells(*map, [](MapCell* c, int, int) { c->Level = 4; });
        const int x = map->size_.mapWidth, y = map->size_.mapHeight;
        map->PlaceWaterDetailTile(map->slopeSetPiecesIndex_, x | (y<<16), 0, 8);
        MapCell* platform = map->GetCellAt(x,y+1);
        Check(platform->Height == 3 && platform->Level == 8, "actual ramp01 platform starts at top level");
        MapCell* corner = map->GetCellAt(x-1,y+1);
        map->GetCellAt(x-1,y)->Level = 8;
        Check((map->CliffMask(corner) & 0x02) == 0,
              "ramp top does not create a new cliff edge inside the opening");
        map->PlaceCliffPiece(corner,-1);
        Check(platform->Level == 8, "corner placement preserves ramp01 platform");
    }

    void FailedRampLeavesCliffs()
    {
        const int dx[4]={0,1,0,-1}, dy[4]={-1,0,1,0};
        for (int d=0; d<4; ++d)
        {
            auto map=std::make_unique<RandomMapGenerator>();
            Prepare(*map);
            const int x=map->size_.mapWidth, y=map->size_.mapHeight;
            ForCells(*map,[&](MapCell* c,int cx,int cy) {
                const bool high=(cx-x)*dx[d]+(cy-y)*dy[d]<=0;
                c->Level=high ? 8 : 4;
                map->WorkAt(cx,cy).data[14]=high ? 1 : 0;
            });
            map->CreateRegionRecord(map->GetCellAt(x+dx[d],y+dy[d])->MapCoords);
            MapRegion* high=map->CreateRegionRecord(map->GetCellAt(x,y)->MapCoords);
            for (int n=3;n<=5;++n) for (int t=-9;t<=9;++t)
                map->GetCellAt(x+n*dx[d]-t*dy[d],y+n*dy[d]+t*dx[d])->IsoTileTypeIndex=map->greenTileIndex_;
            const uint64_t before=Fingerprint(*map);
            Check(!map->StraightRampAt(high,map->GetCellAt(x,y),0), "blocked ramp is rejected before any writes");
            Check(before==Fingerprint(*map), "failed ramp leaves original cliff height field intact");
            map->FixCliffLevels();
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            int walls=0;
            for (int t=-2;t<=2;++t)
            for (int n=0;n<=2;++n)
            {
                const MapCell* c=map->GetCellAt(x+dx[d]*n-dy[d]*t,y+dy[d]*n+dx[d]*t);
                if (c && c->IsoTileTypeIndex>=map->shoreTileIndex_ && c->IsoTileTypeIndex<map->shoreTileIndex_+40) ++walls;
            }
            Check(walls>0, "rejected ramp site is covered by normal cliff art");
            CheckHeightRange(*map);
        }
    }

    void LongCliffCoverage()
    {
        for (int direction = 0; direction < 4; ++direction)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 2026);
            const int nx[4] = {0,1,0,-1}, ny[4] = {-1,0,1,0};
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                const bool high = (cx-x)*nx[direction]+(cy-y)*ny[direction] <= 0;
                c->Level = high ? 8 : 4;
                map->WorkAt(cx,cy).data[14] = high ? 1 : 0;
            });
            map->CreateRegionRecord(map->GetCellAt(x+nx[direction],y+ny[direction])->MapCoords);
            map->CreateRegionRecord(map->GetCellAt(x,y)->MapCoords);
            std::vector<int> eligible;
            for (int t = -map->size_.mapWidth; t <= map->size_.mapWidth; ++t)
            {
                const int cx=x-ny[direction]*t, cy=y+nx[direction]*t;
                MapCell* c=map->GetCellAt(cx,cy);
                if (c && map->StraightRampAt(map->FindRegionById(1),c,0,true)) eligible.push_back(t);
            }
            Check(eligible.size() > 50, "long cliff fixture spans more than fifty legal anchor cells");
            map->PlaceCliffRamps();
            std::vector<int> openings;
            for (int t : eligible)
            {
                const MapCell* c=map->GetCellAt(x+nx[direction]-ny[direction]*t,y+ny[direction]+nx[direction]*t);
                if (c && c->IsoTileTypeIndex >= map->rampBaseIndex_ && c->IsoTileTypeIndex < map->rampBaseIndex_+4)
                    openings.push_back(t);
            }
            Check(!openings.empty(), "long cliff receives ramps");
            for (int t : eligible)
            {
                int nearest=10000;
                for (int o : openings) nearest=(std::min)(nearest,std::abs(o-t));
                Check(nearest <= 25, "long cliff legal anchor is within twenty-five cells of an opening");
            }
        }
    }

    void StraightRamps()
    {
        const int dx[] = { 0, 1, 0, -1 };
        const int dy[] = { -1, 0, 1, 0 };
        for(int theater:TestTheaters())
        {
        auto art=std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*art,theater);
        for (int direction = 0; direction < 4; ++direction)
        for (int automatic = 0; automatic < 2; ++automatic)
        for (int topLevel : { 4, 8, 12 })
        for (int span : { 8, 10, 12 })
        {
            if (!automatic && span != 8) continue;
            auto map = std::make_unique<RandomMapGenerator>();
            map->tileCellAttrs_=art->tileCellAttrs_;
            Prepare(*map, 123, theater);
            const int x = map->size_.mapWidth;
            const int y = map->size_.mapHeight;
            const int nx = dx[direction], ny = dy[direction];
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                const bool high = (cx - x) * nx + (cy - y) * ny <= 0;
                c->Level = high ? topLevel : topLevel - 4;
                c->IsoTileTypeIndex = 0;
                c->SlopeIndex = 0;
                map->workCells_[cx + map->size_.workSide * cy].data[14] = high ? 1 : 0;
            });
            MapRegion* low = map->CreateRegionRecord(map->GetCellAt(x + nx, y + ny)->MapCoords);
            MapRegion* high = map->CreateRegionRecord(map->GetCellAt(x, y)->MapCoords);
            Check(low->id == 0 && high->id == 1, "region zero is valid");
            const auto markLanding = [&](int tile) {
                for (int n=3;n<=7;++n) for (int t=-9;t<=9;++t)
                    map->GetCellAt(x+nx*n-ny*t,y+ny*n+nx*t)->IsoTileTypeIndex=tile;
            };
            // Close the lower landing across the native footprints. A
            // single wet cell beside a stagger can have a different dry exit.
            markLanding(map->waterTileIndex_);
            const uint64_t blockedHash = Fingerprint(*map);
            Check(!map->StraightRampAt(high,map->GetCellAt(x,y),-1,true,span),
                  "preview rejects every grade ending in water");
            Check(!map->FitCliffRampAt(high,map->GetCellAt(x,y),-1,span),"blocked grade is rejected on commit");
            Check(Fingerprint(*map) == blockedHash, "blocked ramp leaves terrain unchanged");
            markLanding(0);
            const uint64_t interiorHash = Fingerprint(*map);
            Check(!map->StraightRampAt(high, map->GetCellAt(x - nx * 6, y - ny * 6), -1),
                  "no ramp pit carved inside plateau");
            Check(Fingerprint(*map) == interiorHash, "interior rejection leaves terrain unchanged");
            const R250Random rngBefore = map->RNG();
            const bool previews=map->StraightRampAt(high,map->GetCellAt(x,y),-1,true,span);
            if (!previews) std::printf("ramp fixture direction=%d level=%d span=%d\n",direction,topLevel,span);
            Check(previews,"legal ramp preview succeeds");
            Check(Fingerprint(*map) == interiorHash, "ramp preview is read only");
            R250Random rngExpected = rngBefore, rngActual = map->RNG();
            Check(rngExpected.Next() == rngActual.Next(), "ramp preview consumes no RNG");
            const bool made = automatic
                ? map->StraightRampAt(high, map->GetCellAt(x, y), -1, false, span)
                : map->FitCliffRampAt(high,map->GetCellAt(x,y),0);
            Check(made, "straight ramp on flat cliff in each direction");
            if (!made)
                continue;
            std::vector<MapCell*> grade;
            int endPieces = 0;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                if (map->IsRampArtCell(c) || (c->Level>topLevel-4 && c->Level<topLevel))
                    grade.push_back(c);
                else {
                    const int old=(cx-x)*nx+(cy-y)*ny<=0 ? topLevel : topLevel-4;
                    if (c->Level!=old) {
                        bool hasGradeEdge=false;
                        constexpr int edge[][2]{{3,2},{0,3},{0,1},{1,2}};
                        for (int d=0;d<4;++d) {
                            const auto* next=map->GetCellAt(cx+dx[d],cy+dy[d]);
                            if (!next || !map->IsRampArtCell(next) || !next->SlopeIndex || next->SlopeIndex>=19) continue;
                            const auto& corners=MapGenHills::Corners[next->SlopeIndex];
                            hasGradeEdge |= next->Level+corners[edge[d][0]]==c->Level
                                && next->Level+corners[edge[d][1]]==c->Level;
                        }
                        Check(hasGradeEdge,"every changed flat cell directly supports an actual edge of the grade");
                        grade.push_back(c);
                    }
                }
                if (c->IsoTileTypeIndex >= map->slopeSetPiecesIndex_
                    && c->IsoTileTypeIndex < map->slopeSetPiecesIndex_ + 10)
                {
                    ++endPieces;
                    Check(map->TileCellHasFrame(c->IsoTileTypeIndex, c->Height), "no invalid ramp subtile placed by builder");
                }
                Check(c->Level >= topLevel - 4 && c->Level <= topLevel,
                      "ramp stays inside the selected four-level elevation interval");
            });
            Check(endPieces >= 14, "original multi-cell ramp end pieces retained");
            const auto initial=map->CaptureTerrainConnections();
            const auto initialArt=MapGenConnections::Check(initial);
            MapGenConnections::RampFlankPairs crossings;
            Check(map->FitDryRampFootprint(grade,topLevel)
                && MapGenConnections::CliffDirectionRuns(initial,initialArt,&crossings).empty()
                && crossings.size()==1,"the actual grade connects both original banks, with one paired ramp and no straight section over six");
            if (automatic && direction==0 && topLevel==8 && span==8) {
                MapCell* landing=nullptr;
                for (const auto* wing : grade) {
                    const auto* frame=map->TileCellAttrAt(wing->IsoTileTypeIndex,wing->Height);
                    if (!map->IsBigRampPiece(wing) || !wing->SlopeIndex || !frame || frame->terrainType==15) continue;
                    for (int d=0;d<4 && !landing;++d) {
                        auto* bank=map->GetCellAt((wing->MapCoords&0xffff)+dx[d],(wing->MapCoords>>16)+dy[d]);
                        if (bank && map->IsPlaceholderTile(bank)
                            && std::find(grade.begin(),grade.end(),bank)==grade.end()) landing=bank;
                    }
                    if (landing) break;
                }
                Check(landing!=nullptr,"the original bank touches a walkable native flank");
                if (landing) {
                    const auto original=landing->Level;
                    landing->Level=original==topLevel ? topLevel-4 : topLevel;
                    Check(!map->FitDryRampFootprint(grade,topLevel),"a native flank cannot overhang an incompatible original bank");
                    landing->Level=original;
                }
            }
            std::vector<std::pair<const MapCell*,int>> landings;
            for (const auto& at : map->rampTransactions_.back().bankCells) {
                const auto* bank=map->GetCellAt(at.first,at.second);
                landings.emplace_back(bank,bank->Level);
            }
            map->FixCliffLevels();
            Check(std::all_of(landings.begin(),landings.end(),[](const auto& bank){return bank.first->Level==bank.second;}),
                "the height pass preserves every verified ramp landing");
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            map->ResolveTerrainSeams();
            map->RemoveCliffsOverRamps();
            const auto painted=map->CaptureTerrainConnections();
            const auto paintedArt=MapGenConnections::Check(painted);
            MapGenConnections::RampFlankPairs paintedCrossings;
            MapGenConnections::CliffDirectionRuns(painted,paintedArt,&paintedCrossings);
            Check(paintedCrossings==crossings,"both original ramp wings and their connected tread survive cliff painting");
            for (int sign : { -1, 1 })
            {
                int facade = 0;
                for (int t = 2; t <= 8; ++t)
                for (int n = -2; n <= 4; ++n)
                {
                    const MapCell* c = map->GetCellAt(x + nx * n - ny * t * sign,
                                                      y + ny * n + nx * t * sign);
                    if (c && c->IsoTileTypeIndex >= map->shoreTileIndex_
                        && c->IsoTileTypeIndex < map->shoreTileIndex_ + 40)
                        ++facade;
                }
                Check(facade > 0, "both ramp flanks retain cliff facades");
            }
            struct RampCell { MapCell* cell; int tile, height, level, slope; };
            std::vector<RampCell> protectedRamp;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                const int n = (cx - x) * nx + (cy - y) * ny;
                const int t = -(cx - x) * ny + (cy - y) * nx;
                if (n >= -1 && n <= 6 && std::abs(t) <= 4 && map->IsBigRampPiece(c))
                    protectedRamp.push_back({ c, c->IsoTileTypeIndex, c->Height, c->Level, c->SlopeIndex });
            });
            map->MarkHillProtection();
            for (int heightDelta : { 2, -2 })
            {
                map->BuildElevationGrid();
                ForCells(*map, [&](MapCell*, int cx, int cy) {
                    *reinterpret_cast<double*>(map->workCells_[cx + map->size_.workSide * cy].data + 2)
                        = static_cast<double>(heightDelta);
                });
                map->ApplyElevationLevels();
                map->FinalizeElevationSlopes();
                map->MergeSlopeBlocks();
            }
            for (const RampCell& c : protectedRamp)
                Check(c.cell->Level == c.level && c.cell->IsoTileTypeIndex == c.tile
                    && c.cell->Height == c.height && c.cell->SlopeIndex == c.slope,
                    "ordinary hill propagation preserves ramp band, end pieces and entrances");
            CheckHeightRange(*map);
            std::printf("ramp theater=%d direction=%d auto=%d top=%d width=%d made=%d ends=%d\n",
                        theater, direction, automatic, topLevel, span - 5, made, endPieces);
        }
        }
    }

    void Plateaus()
    {
        std::set<uint64_t> layouts;
        std::set<int> terraceWidths;
        bool sampledLevels[13] = {};
        for (uint32_t seed : { 1u, 7u, 42u, 123u, 2026u, 987654u })
        {
            uint64_t first = 0;
            for (int repeat = 0; repeat < 2; ++repeat)
            {
                auto map = std::make_unique<RandomMapGenerator>();
                Prepare(*map, seed);
                map->NormalizeTerrainDatum();
                const R250Random rngBefore = map->RNG();
                map->BuildCliffPlateaus();
                map->SmoothCliffShape();
                map->TrimUnwallableCliffRim();
                map->EnforceMaxLevelStep();
                ForCells(*map, [&](MapCell* c, int x, int y) {
                    if (c->Level < 4 || c->Level > 8) return;
                    const int dx[4]={1,0,-1,0}, dy[4]={0,1,0,-1};
                    for (int d=0;d<4;++d)
                    {
                        const MapCell* low=map->GetCellAt(x-dx[d],y-dy[d]);
                        if (!low || low->Level!=c->Level-4) continue;
                        for (int width=1;width<=24;++width)
                        {
                            const MapCell* next=map->GetCellAt(x+dx[d]*width,y+dy[d]*width);
                            if (!next || next->Level!=c->Level)
                            {
                                if (next && next->Level==c->Level+4) terraceWidths.insert(width);
                                break;
                            }
                        }
                    }
                });
                R250Random expected = rngBefore;
                R250Random actual = map->RNG();
                Check(expected.Next() == actual.Next(), "shaping does not consume map RNG");
                map->FinalTerrainAudit();
                const auto& st = map->GetTerrainAuditStats();
                Check(st.plateauBlocks > 0 && st.highCells >= 800,
                      "open map contains substantial plateau terrain, including fused broad bases");
                Check(st.levelStepOver4 == 0, "all terrace edges are one cliff level");
                int longestStraight = 0, thinTeeth = 0;
                ForCells(*map, [&](MapCell* c, int x, int y) {
                    if (c->Level <= map->baseLevel_) return;
                    int neighbors = 0;
                    const int dx[4]={1,0,-1,0}, dy[4]={0,1,0,-1};
                    for (int d=0; d<4; ++d)
                    {
                        const MapCell* n=map->GetCellAt(x+dx[d],y+dy[d]);
                        if (n && n->Level>=c->Level) ++neighbors;
                        if (n && n->Level>=c->Level) continue;
                        int length=0;
                        while (length<map->size_.workSide)
                        {
                            const int cx=x-dy[d]*length, cy=y+dx[d]*length;
                            const MapCell* a=map->GetCellAt(cx,cy);
                            const MapCell* b=map->GetCellAt(cx+dx[d],cy+dy[d]);
                            if (!a || a->Level<c->Level || (b && b->Level>=c->Level)) break;
                            ++length;
                        }
                        longestStraight=(std::max)(longestStraight,length);
                    }
                    if (neighbors<=1) ++thinTeeth;
                });
                Check(longestStraight<=24, "no new plateau contains an axis-aligned straight cliff longer than twenty-four cells");
                Check(thinTeeth==0, "contour perturbation creates no isolated one-cell teeth");
                Check(st.cliffContourEdges>0 && st.cliffContourTurns*100<st.cliffContourEdges*75,
                      "contour curvature stays below checkerboard zigzag density");
                if (repeat==0) std::printf("contour seed=%u longest=%d teeth=%d turns-per100=%d stair=%d\n", seed,
                    longestStraight,thinTeeth,100*st.cliffContourTurns/(std::max)(1,st.cliffContourEdges),
                    st.longestStairRun);
                Check(st.longestStairRun <= 16,
                      "no unbroken corner staircase longer than sixteen pieces");
                Check(st.cliffContourTurns > st.cliffContourBends,
                      "plateaus include diagonal segments instead of only rectangular outlines");
                int maxLevel = 4;
                ForCells(*map, [&](MapCell* c, int, int) {
                    maxLevel = (std::max)(maxLevel, c->Level);
                });
                Check(maxLevel >= 4 && maxLevel <= 12, "random terrace depth stays inside the height budget");
                CheckHeightRange(*map);
                ForCells(*map, [&](MapCell* c, int, int) {
                    if (c->Level >= 0 && c->Level <= 12) sampledLevels[c->Level] = true;
                });
                Check(st.cliffContourTurns > st.plateauBlocks * 4,
                      "plateau outlines are not just rectangles");
                const uint64_t hash = Fingerprint(*map);
                if (repeat == 0)
                {
                    first = hash;
                    layouts.insert(hash);
                    std::printf("plateau seed=%u blocks=%d high=%d max=%d\n",
                                seed, st.plateauBlocks, st.highCells, maxLevel);
                }
                else
                    Check(hash == first, "same seed produces identical terrain");
            }
        }
        Check(sampledLevels[0] && sampledLevels[4] && sampledLevels[8] && sampledLevels[12],
              "production samples contain all three terrace heights as well as base terrain");
        Check(layouts.size() >= 5, "different seeds produce different plateau layouts");
        Check(terraceWidths.size() >= 5 && *terraceWidths.begin() < 8 && *terraceWidths.rbegin() > 11,
              "terrace separation includes close and wide sections rather than fixed concentric rings");
    }

    // ---- [Phase1] cliff density slider and area scaling --------------------
    void CliffDensityAndScale()
    {
        // density 0: the whole cliff chain (including vanilla's cross-map cliffs) does not run - pure flat ground.
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Check(map->GenerateMapBody(Config(2026, 0, 0)), "density-0 map init");
            map->InitRegions();
            map->MakeRegions();
            map->FinalTerrainAudit();
            const auto& st = map->GetTerrainAuditStats();
            Check(st.cliffCells == 0, "cliff density zero leaves no cliff pieces");
            Check(st.plateauBlocks == 0, "cliff density zero raises no plateaus");
            Check(st.levelStepOver4 == 0, "cliff density zero keeps the field flat");
        }
        // area scaling: same seed, same density, 4x the area gives at least twice the plateau count.
        auto countBlocks = [this](uint32_t seed, int width, int height)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(seed);
            cfg.overrideMapWidth = width;
            cfg.overrideMapHeight = height;
            if (!map->GenerateMapBody(cfg))
                return -1;
            map->NormalizeTerrainDatum();
            map->BuildCliffPlateaus();
            map->SmoothCliffShape();
            map->TrimUnwallableCliffRim();
            map->EnforceMaxLevelStep();
            map->FinalTerrainAudit();
            Check(map->GetTerrainAuditStats().highCells >= 800,
                  "area-scaled map retains substantial high ground even when its base is fused");
            return map->GetTerrainAuditStats().plateauBlocks;
        };
        const int blocksSmall = countBlocks(2026, 90, 90);
        const int blocksLarge = countBlocks(2026, 180, 180);
        Check(blocksSmall > 0, "baseline ninety-by-ninety map generates elevated terrain");
        Check(blocksLarge >= blocksSmall * 2,
              "quadrupling the map area at least doubles the massif count");
        std::printf("scale blocks(90x90)=%d blocks(180x180)=%d\n", blocksSmall, blocksLarge);
    }

    // ---- [Phase1] water amount slider quota ---------------------------------
    void WaterQuota()
    {
        auto waterCellsAt = [&](int water, uint32_t seed)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            LoadTheaterFixture(*map,0);
            Check(map->GenerateMapBody(Config(seed, 0, 50, water)), "water map init");
            // Matches CMapGenBridge::Run's dispatch: 3/4 with a non-zero water amount takes the special water
            // type; a water amount of zero keeps GenerateMapBody's pure flat ground and calls no water stage.
            if (water > 0)
                map->GenerateSpecialTerrain();
            map->FinalTerrainAudit();
            return map->GetTerrainAuditStats().waterCells;
        };
        const int none = waterCellsAt(0, 2026);
        const int low = waterCellsAt(30, 2026);
        const int high = waterCellsAt(100, 2026);
        const int highRepeat = waterCellsAt(100, 2026);
        Check(none == 0, "water slider zero produces a completely dry map");
        Check(low > 0, "a small water quota still carves some water");
        Check(high > low, "the highest quota leaves more water than a low quota");
        Check(high == highRepeat, "water quota generation is reproducible");
        std::printf("water none=%d low=%d high=%d\n", none, low, high);
        double coverageTotals[3]={};
        for (uint32_t seed : {1u, 7u, 42u, 123u, 2026u, 987654u})
        for(int theater:TestTheaters())
        {
            int densityIndex=0;
            for (int water : {30, 60, 100})
            {
                auto map = std::make_unique<RandomMapGenerator>();
                auto cfg = Config(seed, theater, 50, water);
                cfg.landType = theater ? RmLandType::Inland : RmLandType::Mountainous;
                LoadTheaterFixture(*map,theater);
                Check(map->GenerateMapBody(cfg), "water coverage map init");
                map->GenerateSpecialTerrain();
                int total = 0;double wet = 0;
                ForCells(*map, [&](MapCell* c, int, int) {
                    ++total;
                    if (map->IsWaterTile(c)) ++wet;
                    else if(map->IsShoreTile(c)) {
                        const auto* frame=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                        if(frame && frame->terrainType!=14)wet+=.5;
                    }
                });
                Check(wet>0 && wet<total*.75,"legacy water carving retains both real water and usable land without filling a mandatory quota");
                coverageTotals[densityIndex++]+=wet/total;
                Check(map->baseLevel_ == 4, "river does not raise all surrounding land into a parallel canyon");
                std::printf("coverage seed=%u theater=%d slider=%d wet=%.1f total=%d\n",
                            seed, theater, water, wet, total);
            }
        }
        Check(coverageTotals[2]>coverageTotals[1] && coverageTotals[1]>coverageTotals[0],
              "water coverage rises across the fixed seed ensemble while individual natural rivers may vary");
        for (uint32_t seed : {1u, 7u, 42u, 2026u})
        {
            int areas[2] = {};
            for (int index = 0; index < 2; ++index)
            {
                auto map = std::make_unique<RandomMapGenerator>();
                LoadTheaterFixture(*map,0);
                Check(map->GenerateMapBody(Config(seed, 0, 50, index ? 100 : 30)), "lake size fixture init");
                ++map->genCode_;
                Check(map->GenerateLake(0, index ? 700 : 250), "specified-size lake grows successfully");
                ForCells(*map, [&](MapCell* c, int, int) { if (map->IsWaterTile(c)) ++areas[index]; });
            }
            Check(areas[1] > areas[0] * 2, "larger lake target increases area rather than just lake count");
        }
    }

    void InlandWaterBudget()
    {
        // Keep the reported preview seed and settings across the boundary
        // between the river budget and the original coastal water layout.
        constexpr uint32_t globalSeed = 3691958491u;
        constexpr uint32_t mapSeed = 357940535u;
        int previousWet = 0;
        for (int density : {10, 30, 67, 68, 69, 70}) {
            auto map = std::make_unique<RandomMapGenerator>();
            auto settings = map->GetSettings();
            settings.MinTiberium = settings.MaxTiberium = 80 * 55 / 2;
            settings.VegetationMinimums.assign(5, 26);
            settings.VegetationMaximums.assign(5, 26);
            map->SetSettings(settings);
            auto cfg = Config(mapSeed, 0, 32, density);
            cfg.global = map->RollGlobalOptions(globalSeed);
            cfg.randomSeed = cfg.global.seed04C;
            cfg.global.cliffDensity = 32;
            cfg.global.waterAmount = density;
            cfg.landType = RmLandType::Inland;
            cfg.overrideMapWidth = 80;
            cfg.overrideMapHeight = 120;
            cfg.playerCount = 2;
            cfg.connectivity = 31;
            cfg.SetEditorControls(9, 26, false, 4);
            LoadTheaterFixture(*map, 0);
            const bool initialized = map->GenerateMapBody(cfg);
            Check(initialized, "reported inland water sample initializes");
            if (!initialized) return;
            LoadRampAttrs(*map);
            map->GenerateSpecialTerrain(false);

            if (density == 70) {
                int openWater = 0;
                ForCells(*map, [&](MapCell* cell, int, int) { openWater += map->IsWaterTile(cell); });
                Check(map->seaWaterCode_ >= 0 && map->plannedRiverPaths_ == 1 && openWater == 4526,
                    "W70 restores the original coastal outline for the recorded seed");
                continue;
            }
            const int wet = map->CountInlandWetCells();
            const int target = static_cast<int>(map->cellCount_ * MapGenControls::WaterFraction(density) + .5);
            const int riverWet = static_cast<int>(std::count(map->riverChannelMask_.begin(), map->riverChannelMask_.end(), 1));
            std::printf("INLAND-WATER density=%d target=%d wet=%d river-wet=%d rivers=%d lakes=%d edge=%d\n",
                density, target, wet, riverWet, map->plannedRiverPaths_, map->plannedLakes_, map->seaWaterCode_ >= 0);
            Check(std::abs(wet - target) <= map->cellCount_ / 200, "the finished water plan tracks the slider within half a percent of the map");
            Check(wet >= previousWet, "wet coverage increases across the reported slider settings");
            Check(map->seaWaterCode_ < 0 && riverWet * 2 > wet,
                "rivers carry most of the water below seventy in the reported sample");
            previousWet = wet;
        }
    }

    void CliffDirectionRegressions()
    {
        for(int theater:TestTheaters())
        for (int obstacle : {0, 1})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [](MapCell* c, int, int) {
                c->Level = 4; c->IsoTileTypeIndex = 0; c->Height = 0; c->SlopeIndex = 0;
            });
            map->GetCellAt(x, y - 1)->Level = 8;
            map->GetCellAt(x + 1, y - 1)->Level = 8;
            MapCell* blocked = map->GetCellAt(x + 1, y + 1);
            const int blockedTile = obstacle ? map->shorePieces_ : map->waterTileIndex_;
            blocked->IsoTileTypeIndex = blockedTile;
            Check(map->CliffMask(map->GetCellAt(x, y)) == 129, "front cliff fixture mask");
            Check(map->PlaceCliffPiece(map->GetCellAt(x, y), -1), "front cliff near water places");
            const auto* northWall = map->GetCellAt(x, y);
            const auto* northFoot = map->GetCellAt(x, y+1);
            Check(northWall->IsoTileTypeIndex == map->shoreTileIndex_ + 7 && northWall->Height == 0
                && northFoot->IsoTileTypeIndex == northWall->IsoTileTypeIndex && northFoot->Height == 1
                && northWall->Level == northFoot->Level+4,
                  "blocked north-facing cliff retains its complete north wall and foot pair");
            Check(blocked->IsoTileTypeIndex == blockedTile, "directional fallback preserves water and shore");

            MapCell* corner = map->GetCellAt(x + 10, y);
            for (int slot : {1, 23, 35})
            {
                corner->IsoTileTypeIndex = map->shoreTileIndex_ + 33;
                corner->Level = 8;
                map->cliffStamps_.clear();
                map->cliffStamps_.push_back({static_cast<int16_t>(x + 10), static_cast<int16_t>(y),
                    static_cast<int16_t>(x + 10), static_cast<int16_t>(y),
                    static_cast<uint8_t>(slot), 0, 4, 1});
                map->cliffStamps_.push_back({static_cast<int16_t>(x + 10), static_cast<int16_t>(y),
                    static_cast<int16_t>(x + 11), static_cast<int16_t>(y),
                    static_cast<uint8_t>(slot), 1, 4, 0});
                map->RepairCliffPieces();
                Check(corner->IsoTileTypeIndex == map->shoreTileIndex_ + 33,
                      "repair of an old strip cannot replace a newer corner from another variant group");
            }
            Check(map->CliffSingleSlot(23) == 26 && map->CliffSingleSlot(35) == 38
                && map->CliffSingleSlot(5) == 39 && map->CliffSingleSlot(15) == 40,
                "single-cell fallback distinguishes all four wall directions");
        }
    }

    void CoastCliffPlacement()
    {
        for(int theater:TestTheaters())
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            const IsoFootprint* fp = map->FootprintForTile(map->shoreTileIndex_ + 3);
            Check(fp && fp->w > 1 && fp->h > 1, "multi-cell cliff fixture");
            if (!fp) continue;
            MapCell* blocked = map->GetCellAt(x + 1, y + 1);
            for (int tile : { map->waterTileIndex_, map->shorePieces_, map->slopeSetPiecesIndex_ })
            {
                ForCells(*map, [](MapCell* c, int, int) {
                    c->IsoTileTypeIndex = 0; c->Level = 4; c->Height = 0;
                });
                blocked->IsoTileTypeIndex = tile;
                const uint64_t before = Fingerprint(*map);
                map->currentBuildingType_ = map->shoreTileIndex_ + 3;
                map->SetFoundationCenter(CellStruct{ static_cast<int16_t>(x), static_cast<int16_t>(y) });
                bool placed = true;
                Check(!map->PlaceIsoTile(0, 0, 4, -1, &placed, 0) && !placed,
                      "cliff overlapping water, shore or ramp is rejected");
                Check(Fingerprint(*map) == before, "rejected cliff placement is atomic");
            }
            blocked->IsoTileTypeIndex = 0;
            MapCell* adjacentShore = map->GetCellAt(x - 1, y);
            adjacentShore->IsoTileTypeIndex = map->shorePieces_;
            bool placed = false;
            Check(map->PlaceIsoTile(0, 0, 4, -1, &placed, 0) && placed,
                  "non-overlapping cliff may be adjacent to shore");
            Check(adjacentShore->IsoTileTypeIndex == map->shorePieces_, "adjacent shore preserved");
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial == 0, "complete cliff footprint passes audit");
            blocked->IsoTileTypeIndex = 0;
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial > 0, "missing cliff cell is detected without stamp history");
        }
    }

    void InitialCliffLayout()
    {
        for (int ground : {0, 4, 8})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [&](MapCell* c, int, int) { c->Level = ground; });
            std::vector<std::pair<MapCell*, int>> bad, straight;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                if (cx < x || cy < y) bad.emplace_back(c, ground + 4);
                if (cy < y) straight.emplace_back(c, ground + 4);
            });
            const uint64_t before = Fingerprint(*map);
            const R250Random rngBefore = map->RNG();
            Check(!map->CliffLayoutFits(bad), "initial front-wall intersection is rejected before terrain is raised");
            Check(map->CliffLayoutFits(straight), "a straight cliff boundary remains a valid initial layout");
            for (int horizontal : {2, 3})
            for (int vertical : {2, 3})
            {
                std::vector<std::pair<MapCell*, int>> bend;
                for (int dy = -2; dy < vertical; ++dy)
                for (int dx = -2; dx < horizontal; ++dx)
                    if (dx < 0 || dy < 0)
                        bend.emplace_back(map->GetCellAt(x + dx, y + dy), ground + 4);
                Check(!map->CliffLayoutFits(bend), "initial geometry detects short front-wall intersections");
                const size_t oldSize = bend.size();
                Check(map->RepairCliffLayout(bend), "a front-wall intersection is repaired before placement");
                Check(bend.size() >= oldSize, "layout repair preserves the highland rather than deleting the candidate");
                Check(map->CliffLayoutFits(bend), "the repaired candidate passes the same layout precheck");
            }
            Check(Fingerprint(*map) == before, "layout rejection leaves every terrain cell unchanged");
            R250Random expected = rngBefore, actual = map->RNG();
            Check(expected.Next() == actual.Next(), "initial layout validation consumes no map RNG");
        }
    }

    void TerrainVariety()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map, 781845687u);
        const uint64_t before = Fingerprint(*map);
        const R250Random rngBefore = map->RNG();
        std::set<int> clearances;
        for (int y = 0; y < 200; ++y)
        for (int x = 0; x < 200; ++x)
        {
            const int r = map->CoastalCliffClearance(x, y);
            clearances.insert(r);
            Check(r == 3, "shore protection only reserves the original footprint apron");
            Check(std::abs(r - map->CoastalCliffClearance(x + 1, y)) <= 1
                && std::abs(r - map->CoastalCliffClearance(x, y + 1)) <= 1,
                "river clearance varies continuously rather than as per-cell white noise");
        }
        Check(clearances.size() == 1, "independent contours, not an enlarged shoreline mask, determine cliff distance");
        std::set<uint64_t> shapes;
        int elongated = 0, concave = 0, networks = 0, basins = 0;
        const int rx = 30, ry = 32, w = 2 * rx + 3;
        for (uint32_t seed = 1; seed <= 64; ++seed)
        {
            const auto shape = map->PlateauContour(rx, ry, 1, seed * 2654435761u);
            Check(shape == map->PlateauContour(rx, ry, 1, seed * 2654435761u),
                  "random branch contour is reproducible");
            uint64_t hash = 1469598103934665603ULL;
            int x0 = w, x1 = 0, y0 = w, y1 = 0, cells = 0;
            for (size_t i = 0; i < shape.size(); ++i)
            {
                hash = (hash ^ static_cast<uint64_t>(shape[i])) * 1099511628211ULL;
                if (!shape[i]) continue;
                const int x = static_cast<int>(i) % w, y = static_cast<int>(i) / w;
                x0 = (std::min)(x0, x); x1 = (std::max)(x1, x);
                y0 = (std::min)(y0, y); y1 = (std::max)(y1, y); ++cells;
            }
            shapes.insert(hash);
            if ((std::max)(x1 - x0, y1 - y0) * 10 > (std::min)(x1 - x0, y1 - y0) * 17) ++elongated;
            if (cells * 100 < (x1 - x0 + 1) * (y1 - y0 + 1) * 64) ++concave;
        }
        Check(shapes.size() == 64 && elongated > 0 && concave > 0,
              "continuous random skeletons produce distinct long and multi-arm shapes without letter templates");
        for (uint32_t seed : {1u, 7u, 42u, 123u, 2026u, 987654u})
        {
            auto generated = std::make_unique<RandomMapGenerator>();
            Prepare(*generated, seed);
            generated->NormalizeTerrainDatum();
            generated->BuildCliffPlateaus();
            networks += generated->generatedNetworks_;
            basins += generated->generatedBasins_;
            std::printf("variety seed=%u networks=%d basins=%d\n", seed,
                        generated->generatedNetworks_, generated->generatedBasins_);
            CheckHeightRange(*generated);
        }
        Check(networks > 0, "random fused branch shapes survive production candidate validation");
        Check(basins > 0, "hollow cliff rings survive production candidate validation");
        const uint32_t hollowSeed = 1024u;
        const auto contour = map->PlateauContour(40, 42, 3, hollowSeed);
        for (int base : {0, 4, 8})
        {
            const auto levels = map->PlateauElevations(contour, 40, 42, 3, base, hollowSeed, true);
            int low = 20, high = 0;
            for (int level : levels) if (level >= 0) { low = (std::min)(low, level); high = (std::max)(high, level); }
            Check(low >= 0 && low <= base && high == base + 4,
                  "basin has a raised enclosing rim and inner descending floor without negative levels");
            if (base > 0) Check(low < base, "basin genuinely excavates below the original land height");
        }
        Check(Fingerprint(*map) == before, "shape and clearance previews never edit the terrain");
        R250Random expected = rngBefore, actual = map->RNG();
        Check(expected.Next() == actual.Next(), "shape variety never consumes the map RNG stream");
    }

    void InlandRidgeProfiles()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        const auto hasOpenBay = [](const std::vector<int>& height, int side, int minimumWidth)
        {
            constexpr std::pair<int,int> bearings[]{{1,0},{0,1},{1,1},{1,-1}};
            const auto inside = [side](int x, int y) { return x >= 0 && x < side && y >= 0 && y < side; };
            for (const auto [dx,dy] : bearings)
            for (int y = 0; y < side; ++y)
            for (int x = 0; x < side; ++x)
            {
                if (inside(x-dx,y-dy)) continue;
                int floor = 0, gap = 0;
                bool shoulder = false;
                for (int px = x, py = y; inside(px,py); px += dx, py += dy)
                {
                    if (height[px + py * side]) {
                        ++floor;
                        if (shoulder && gap >= minimumWidth && floor >= 3) return true;
                    } else if (floor) {
                        shoulder = floor >= 3;
                        gap = 1;
                        floor = 0;
                    } else if (shoulder) {
                        ++gap;
                    }
                }
            }
            return false;
        };
        constexpr auto ridge = RandomMapGenerator::MassifProfile::DetailedRidge;
        int upperTerraces = 0, accentedOutlines = 0;
        for (int radius : {18,30})
        {
            int openBays = 0;
            bool deepBay = false;
            for (uint32_t seed = 1; seed <= 8; ++seed)
            {
                const uint32_t salt = seed * 2654435761u;
                const auto shape = map->PlateauContour(radius,radius,2,salt,ridge);
                Check(shape == map->PlateauContour(radius,radius,2,salt,ridge),
                    "the inland profile reproduces its plan from the same seed");
                const auto prior = map->PlateauContour(radius,radius,2,salt);
                const auto area = shape.size() - std::count(shape.begin(),shape.end(),0);
                const auto requested = prior.size() - std::count(prior.begin(),prior.end(),0);
                Check(area >= requested && area <= requested + 4,
                    "a change to the silhouette keeps the floor area at each radius");
                openBays += hasOpenBay(shape,2 * radius + 3,radius / 5);
                if (radius != 30) continue;
                deepBay |= hasOpenBay(shape,2 * radius + 3,radius / 2);
                const auto accented = map->PlateauContour(radius, radius, 2, salt, ridge, true);
                int changed = 0;
                for (size_t i = 0; i < shape.size(); ++i) changed += (shape[i] != 0) != (accented[i] != 0);
                const auto accentedArea = accented.size() - std::count(accented.begin(), accented.end(), 0);
                Check(accentedArea >= requested && accentedArea <= requested + 4,
                    "stronger mid-scale bends conserve the planned cliff footprint");
                accentedOutlines += changed >= static_cast<int>(requested / 20);
                const auto stock = map->PlateauElevations(prior,radius,radius,2,0,salt,false);
                const auto fitted=map->PlateauElevations(accented,radius,radius,2,0,salt,false);
                Check(std::equal(fitted.begin(),fitted.end(),accented.begin(),
                    [](int level,int depth) {return (level>=0)==(depth>0);}),
                    "placing upper shelves preserves the complete surveyed lower footprint and its bays");
                const auto terraces = map->PlateauElevations(prior,radius,radius,2,0,salt,false,nullptr,ridge);
                const auto footprint = [](int level) { return level >= 0; };
                Check(std::count_if(stock.begin(),stock.end(),footprint) ==
                    std::count_if(terraces.begin(),terraces.end(),footprint),
                    "reshaping the lower shelf preserves the bottom footprint's cell budget");
                upperTerraces += std::count(terraces.begin(),terraces.end(),8) >= 30;
            }
            Check(openBays >= 3, "ridge profiles can retain broad recesses between solid shoulders at both radii");
            if (radius == 30)
                Check(deepBay, "a wide plateau can retain a deep bay while keeping its floor area");
        }
        Check(upperTerraces >= 6, "broad dry ridges retain room for a meaningful upper terrace");
        Check(accentedOutlines >= 5, "mid-scale bends displace a meaningful part of a broad cliff outline");

        const auto raisedComponents = [](const std::vector<int>& heights, int stride) {
            std::vector<uint8_t> seen(heights.size(), 0);
            int count = 0;
            for (int index = 0; index < static_cast<int>(heights.size()); ++index) {
                if (seen[index] || heights[index] < 8) continue;
                std::vector<int> cells{index};
                seen[index] = 1;
                for (size_t i = 0; i < cells.size(); ++i)
                    for (int step : {-1, 1, -stride, stride}) {
                        const int next = cells[i] + step;
                        if (next < 0 || next >= static_cast<int>(heights.size()) || heights[next] < 8 || seen[next]) continue;
                        seen[next] = 1;
                        cells.push_back(next);
                    }
                if (cells.size() >= 100) ++count;
            }
            return count;
        };
        constexpr auto detailed = RandomMapGenerator::MassifProfile::DetailedPlateau;
        int broadSummits = 0, compactSummits = 0;
        for (uint32_t seed = 1; seed <= 8; ++seed) {
            const uint32_t salt = seed * 2654435761u;
            for (int radius : {18, 46}) {
                const auto base = map->PlateauContour(radius, radius, 3, salt);
                const auto shape = map->PlateauElevations(base, radius, radius, 3, 0, salt, false, nullptr, detailed);
                const int summits = raisedComponents(shape, 2 * radius + 3);
                (radius == 46 ? broadSummits : compactSummits) += summits;
            }
        }
        std::printf("hierarchical upper shelves: compact=%d broad=%d\n", compactSummits, broadSummits);
        Check(broadSummits >= 12 && broadSummits > compactSummits,
            "more supporting land produces separate upper shelves of meaningful area");
    }

    void IndependentTerraces()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        const int rx = 65, ry = 50, w = 2 * rx + 3;
        int multi = 0, offset = 0, mixed = 0;
        for (uint32_t seed = 1; seed <= 24; ++seed)
        {
            const uint32_t salt = seed * 2654435761u;
            const auto contour = map->PlateauContour(rx, ry, 3, salt);
            const auto elevations = map->PlateauElevations(contour, rx, ry, 3, 0, salt, false);
            Check(elevations == map->PlateauElevations(contour, rx, ry, 3, 0, salt, false),
                  "independent terrace previews are deterministic");
            std::vector<uint8_t> seen(elevations.size(), 0);
            int peaks = 0, holes = 0;
            int64_t xBase = 0, yBase = 0, xTop = 0, yTop = 0;
            int nBase = 0, nTop = 0;
            for (int y = 1; y < 2 * ry + 2; ++y)
            for (int x = 1; x < 2 * rx + 2; ++x)
            {
                const int i = x + y * w;
                if (!contour[i]) continue;
                Check(elevations[i] >= 0 && elevations[i] <= 12, "independent terraces respect level budget");
                xBase += x; yBase += y; ++nBase;
                if (elevations[i] == 0) ++holes;
                if (elevations[i] < 8) continue;
                xTop += x; yTop += y; ++nTop;
                if (seen[i]) continue;
                ++peaks;
                std::vector<int> pending{i}; seen[i] = 1;
                for (size_t j = 0; j < pending.size(); ++j)
                    for (int d : {1, -1, w, -w})
                    {
                        const int n = pending[j] + d;
                        if (elevations[n] >= 8 && !seen[n]) { seen[n] = 1; pending.push_back(n); }
                    }
            }
            if (peaks > 1) ++multi;
            if (holes && nTop) ++mixed;
            if (nTop && nBase && (std::abs(xTop * nBase - xBase * nTop)
                + std::abs(yTop * nBase - yBase * nTop)) > int64_t{3} * nBase * nTop) ++offset;
        }
        std::printf("independent samples multi=%d offset=%d mixed=%d\n", multi, offset, mixed);
        Check(multi > 0 && offset > 0 && mixed > 0,
              "a broad base supports multiple off-center summits and pits rather than shrinking rings");

        const int x = map->size_.mapWidth, y = map->size_.mapHeight;
        ForCells(*map, [&](MapCell* c, int, int cy) {
            c->Level = cy < y ? 4 : 0; c->IsoTileTypeIndex = 0; c->SlopeIndex = 0; c->Height = 0;
            if (cy == y + 14) c->IsoTileTypeIndex = map->shorePieces_;
        });
        map->InitRegions();
        map->ReseedRegions();
        const int made = map->PlaceRiverbankRamps();
        Check(made > 0, "a sufficiently wide riverbank receives a real bank-facing cliff ramp");
        Check(map->GetCellAt(x, y + 14)->IsoTileTypeIndex == map->shorePieces_,
              "riverbank ramps do not overwrite the protected shore");
        CheckHeightRange(*map);
    }

    void NarrowCliffGapKeepsRampApron()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        auto config = Config(1159315058u);
        config.overrideMapWidth = 80;
        config.overrideMapHeight = 120;
        const bool initialized = map->GenerateMapBody(config);
        Check(initialized, "ramp apron fixture initializes");
        if (!initialized) return;
        LoadRampAttrs(*map);
        map->baseLevel_ = 0;
        ForCells(*map, [](MapCell* cell, int, int) {
            cell->IsoTileTypeIndex = 0;
            cell->Height = 0;
            cell->Level = 0;
            cell->SlopeIndex = 0;
        });

        const int rampTile = map->slopeSetPiecesIndex_ + 1;
        const auto& frames = map->tileCellAttrs_.at(rampTile);
        for (size_t sub = 0; sub < frames.size(); ++sub)
        {
            const auto& frame = frames[sub];
            if (!frame.hasFrame) continue;
            const int index = static_cast<int>(sub);
            auto* cell = map->GetCellAt(124 + index % frame.cellsInX, 111 + index / frame.cellsInX);
            cell->IsoTileTypeIndex = rampTile;
            cell->Height = static_cast<uint8_t>(sub);
            cell->Level = frame.heightOffset;
            cell->SlopeIndex = frame.rampType;
        }
        map->GetCellAt(131, 117)->Level = 4;
        map->GetCellAt(100, 118)->Level = 4;
        map->GetCellAt(104, 118)->Level = 4;

        const auto* crest = map->GetCellAt(126, 112);
        Check(crest->Level == 4 && crest->IsoTileTypeIndex == rampTile,
              "real ramp crest reaches the level of the detached plateau");
        map->MergeNarrowCliffGaps();
        Check(map->GetCellAt(127, 113)->Level == 0 && map->GetCellAt(128, 114)->Level == 0,
              "the diagonal floor between a ramp and a plateau stays open");
        Check(crest->Level == 4 && crest->IsoTileTypeIndex == rampTile,
              "narrow gap planning preserves the complete ramp crest");
        Check(map->GetCellAt(102, 118)->Level == 4,
              "a narrow gap between two flat plateau components still closes");
    }

    void NestedTerraceClearance()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        // The original wide-river rejection used this three-level massif.
        const int rx = 44, ry = 43, width = 2 * rx + 3, height = 2 * ry + 3;
        const auto options = map->RollGlobalOptions(615275102u);
        const auto salt = map->CoordHash(static_cast<int>(4259690420u), options.seed04C, 0x9A3Du);
        const auto seed = map->CoordHash(172, 79, salt ^ 0x51C7u);
        const auto contour = map->PlateauContour(rx, ry, 3, seed);
        const auto levels = map->PlateauElevations(contour, rx, ry, 3, 0, seed, false);
        Check(*std::max_element(levels.begin(), levels.end()) == 12, "the wide massif still has three tiers");

        int pinched = 0;
        for (int y = 0; y < height; ++y) for (int x = 0; x < width; ++x) {
            const int level = levels[x + y * width];
            if (level < 8) continue;
            bool clear = x >= 2 && y >= 2 && x + 2 < width && y + 2 < height;
            for (int dy = -2; dy <= 2 && clear; ++dy)
                for (int dx = -2; dx <= 2; ++dx)
                    if (levels[x + dx + (y + dy) * width] < level - 4) { clear = false; break; }
            pinched += !clear;
        }
        std::printf("NESTED-TERRACE shelf-pinches=%d\n", pinched);
        Check(pinched == 0, "a parent shelf preserves at least two cells between height edges");

        const char* planOutput = std::getenv("RMG_TEST_TERRACE_PLANS");
        if (planOutput) std::filesystem::create_directories(planOutput);
        for (const int radius : {26, 43}) {
            int closeTerraces = 0, wideTerraces = 0, longestContact = 0;
            const int stride = 2 * radius + 3;
            for (uint32_t i = 1; i <= 12; ++i) {
                const auto shapeSeed = i * 2654435761u;
                const auto foot = map->PlateauContour(radius, radius, 2, shapeSeed);
                const auto tiers = map->PlateauElevations(foot, radius, radius, 2, 0, shapeSeed, false);
                if (planOutput) {
                    std::ofstream plan(std::filesystem::path(planOutput)
                        / (std::to_string(radius) + "-" + std::to_string(i) + ".txt"));
                    for (int y = 0; y < stride; ++y) {
                        for (int x = 0; x < stride; ++x) plan << tiers[x + y * stride] << (x + 1 == stride ? '\n' : ' ');
                    }
                }
                int closeCells = 0, longest = 0;
                for (int direction : {1,-1,stride,-stride}) for (int shared = 3; shared < stride-3; ++shared) {
                    int run = 0;
                    for (int along = 3; along < stride-3; ++along) {
                        const int index = std::abs(direction) == 1 ? shared+along*stride : along+shared*stride;
                        const bool close = tiers[index] == 8 && tiers[index+direction] == 4
                            && tiers[index+2*direction] == 4 && tiers[index+3*direction] < 4;
                        closeCells += close;
                        run = close ? run+1 : 0;
                        longest = (std::max)(longest,run);
                    }
                }
                closeTerraces += closeCells >= 3;
                wideTerraces += closeCells == 0 && std::find(tiers.begin(), tiers.end(), 8) != tiers.end();
                longestContact = (std::max)(longestContact,longest);
                if (closeCells) std::printf("NESTED-TERRACE planned radius=%d seed=%u close-cells=%d run=%d\n",
                    radius, shapeSeed, closeCells,longest);
            }
            std::printf("NESTED-TERRACE radius=%d close-terraces=%d wide-terraces=%d longest-two-cell-contact=%d\n",
                radius, closeTerraces, wideTerraces,longestContact);
            Check(closeTerraces > 0 && wideTerraces > 0 && longestContact >= 5,
                "some ledges run close for multiple rows and others leave more space");
        }
    }

    void CloseTerraceNativeSeams()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map, 0);
        auto cfg = Config(6145987u, 0, 100);
        cfg.overrideMapWidth = 100;
        cfg.overrideMapHeight = 100;
        cfg.connectivity = 100;
        wchar_t output[MAX_PATH]{};
        const auto outputLength = GetEnvironmentVariableW(L"RMG_TEST_NESTED_TERRACE_OUTPUT", output, MAX_PATH);
        const bool saveProof = outputLength && outputLength < MAX_PATH;
        if (saveProof) std::filesystem::create_directories(output);

        const std::array<XY, 4> directions{{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};
        for (size_t direction = 0; direction < directions.size(); ++direction) {
            const auto [nx, ny] = directions[direction];
            const int gap = 3;
            const bool initialized = map->GenerateMapBody(cfg);
            Check(initialized, "nested cliff spacing fixture initializes");
            if (!initialized) return;
            LoadRampAttrs(*map);
            const int cx = map->size_.mapWidth, cy = map->size_.mapHeight;
            const auto at = [&](int along, int across) {
                return XY{cx + nx * along - ny * across, cy + ny * along + nx * across};
            };
            map->InitRegions();
            map->baseLevel_ = 0;
            ForCells(*map, [&](MapCell* cell, int x, int y) {
                const int along = (x - cx) * nx + (y - cy) * ny;
                const int across = (y - cy) * nx - (x - cx) * ny;
                const bool lower = std::abs(along) <= 23 && std::abs(across) <= 23;
                const bool upper = along >= -9 && along <= 23 - gap && std::abs(across) <= 12;
                cell->Level = upper ? 8 : lower ? 4 : 0;
                cell->IsoTileTypeIndex = 0;
                cell->SlopeIndex = 0;
                cell->Height = 0;
            });
            map->SmoothCliffShape();
            map->TrimUnwallableCliffRim();
            map->EnforceMaxLevelStep();
            for (const int crest : {-23, -9}) {
                const auto exit = at(crest, 0);
                map->plannedCliffExits_.push_back({static_cast<int16_t>(exit.first), static_cast<int16_t>(exit.second)});
            }
            map->ReseedRegions();
            map->ConnectRegions();
            map->FixCliffLevels();
            map->EnsurePlateauReachability();
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            map->ResolveTerrainSeams();
            map->FillGreenPlaceholders();

            const auto scene = map->CaptureTerrainConnections();
            const auto audit = MapGenConnections::Check(scene);
            int lowerWall = 0, upperWall = 0;
            for (const auto& piece : audit.pieces) {
                const int along = (piece.x - cx) * nx + (piece.y - cy) * ny;
                const int across = (piece.y - cy) * nx - (piece.x - cx) * ny;
                if (along < 18 || std::abs(across) > 8 || !piece.complete
                    || scene.shapes.at(piece.tile).kind != Kind::Cliff) continue;
                lowerWall += piece.datum == 0;
                upperWall += piece.datum == 4;
            }
            const WheelNetwork wheels(scene, {}, false, false);
            const int base = wheels.Component(at(-32, 5));
            const bool connects = base >= 0 && base == wheels.Component(at(-17, 5))
                && base == wheels.Component(at(4, 0));
            std::printf("NESTED-TERRACE-NATIVE direction=%zu gap=%d lower=%d upper=%d connects=%d hard=%d\n",
                direction, gap, lowerWall, upperWall, int(connects), audit.HardErrors());
            if (audit.HardErrors()) std::printf("%s\n", audit.Json().c_str());
            if (saveProof) {
                const auto name = std::to_string(direction) + "-" + std::to_string(gap);
                const auto directory = std::filesystem::path(output);
                std::ofstream(directory / (name + ".json")) << audit.Json();
                std::ofstream dump(directory / (name + ".txt"));
                ForCells(*map, [&](MapCell* cell, int x, int y) {
                    dump << x << ' ' << y << ' ' << cell->IsoTileTypeIndex << ' ' << int(cell->Height)
                        << ' ' << int(cell->Level) << ' ' << int(cell->SlopeIndex) << '\n';
                });
            }
            Check(audit.HardErrors() == 0, "close terraces have no native structural conflicts");
            Check(lowerWall > 3 && upperWall > 3, "both close faces retain multiple intact native pieces");
            Check(connects, "the three terrace planes keep a wheel route through native ramps");
        }
    }

    void CliffTierFootprintPlanning()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map, 0);
        auto cfg = Config(6145987u, 0, 100);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 100;
        for (const bool alongX : {true,false}) for (const bool fixedLowerEdge : {false,true}) {
            if (!map->GenerateMapBody(cfg)) {
                Check(false,"the dry terrace heightfield initializes");
                return;
            }
            map->baseLevel_ = 0;
            const int center = map->size_.mapWidth;
            const auto at = [&](int along,int across) -> XY {
                return alongX ? XY{center+along,center+across} : XY{center+across,center+along};
            };
            ForCells(*map,[&](MapCell* cell,int x,int y) {
                const int along = (alongX ? x : y) - center;
                cell->IsoTileTypeIndex = 0;
                cell->Height = cell->SlopeIndex = 0;
                cell->OverlayTypeIndex = -1;
                cell->Level = along <= 0 ? 8 : along == 1 ? 4 : 0;
            });
            auto reservations = std::make_shared<TerrainReservations>();
            if (fixedLowerEdge) for (int across = -8; across <= 8; ++across) {
                reservations->frames.insert(at(2,across));
                reservations->frames.insert(at(3,across));
            }
            map->frozenTerrainReservations_ = std::move(reservations);
            map->RepairCliffHeightfield();
            const auto level = [&](int along) {
                const auto [x,y] = at(along,0);
                return map->GetCellAt(x,y)->Level;
            };
            const bool fits = fixedLowerEdge
                ? level(-2) == 8 && level(-1) == 4 && level(0) == 4 && level(1) == 4 && level(2) == 0
                : level(0) == 8 && level(1) == 4 && level(2) == 4 && level(3) == 4 && level(4) == 0;
            Check(fits,"one-cell shelves gain room for both walls without moving fixed cells");
        }
    }

    void BasinAccess()
    {
        for (int base : {0, 4})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(987654u);
            cfg.connectivity = 100;
            cfg.overrideMapWidth = 80;
            cfg.overrideMapHeight = 120;
            LoadTheaterFixture(*map,0);
            Check(map->GenerateMapBody(cfg),"the planned basin loads the native ramp and cliff theatre");
            map->InitRegions();
            const int cx = map->size_.mapWidth, cy = map->size_.mapHeight;
            map->baseLevel_ = base;
            map->generatedBasins_ = 1;
            ForCells(*map, [&](MapCell* c, int x, int y) {
                const int d = (std::max)(std::abs(x - cx), std::abs(y - cy));
                c->Level = d > 30 ? base : d > 17 ? base + 4 : (std::max)(0, base - 4);
                if (base && d >= 6 && d <= 17) c->Level = base;
                c->IsoTileTypeIndex = 0; c->Height = 0; c->SlopeIndex = 0;
            });
            // The hand-drawn height field stands in for the plateau plan.
            // Supply its rim openings just as BuildCliffPlateaus does.
            map->plannedCliffExits_ = {{static_cast<int16_t>(cx+30),static_cast<int16_t>(cy)},
                {static_cast<int16_t>(cx-18),static_cast<int16_t>(cy)}};
            if (base) map->plannedCliffExits_.push_back({static_cast<int16_t>(cx+6),static_cast<int16_t>(cy)});
            map->ReseedRegions();
            map->ConnectRegions();
            map->FixCliffLevels();
            map->EnsurePlateauReachability();
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            map->ResolveTerrainSeams();
            std::vector<uint8_t> seen(static_cast<size_t>(map->size_.workSide) * map->size_.workSide, 0);
            std::vector<CellStruct> pending{{static_cast<int16_t>(cx), static_cast<int16_t>(cy)}};
            seen[cx + map->size_.workSide * cy] = 1;
            const int dx[] = {1, 0, -1, 0}, dy[] = {0, 1, 0, -1};
            const int a[4][2] = {{1,2},{3,2},{0,3},{0,1}};
            const int b[4][2] = {{0,3},{0,1},{1,2},{3,2}};
            bool outside = false;
            for (size_t i = 0; i < pending.size(); ++i)
            {
                const auto pos = pending[i];
                const auto* c = map->GetCellAt(pos.X, pos.Y);
                if (std::abs(pos.X - cx) > 32 || std::abs(pos.Y - cy) > 32) outside = true;
                for (int d = 0; d < 4; ++d)
                {
                    const int x = pos.X + dx[d], y = pos.Y + dy[d];
                    const auto* n = map->GetCellAt(x, y);
                    if (!n || map->IsCliffFamilyTile(n) || n->SlopeIndex > 4) continue;
                    const int index = x + map->size_.workSide * y;
                    if (seen[index] || CornerHeight(c, a[d][0]) != CornerHeight(n, b[d][0])
                        || CornerHeight(c, a[d][1]) != CornerHeight(n, b[d][1])) continue;
                    seen[index] = 1;
                    pending.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y)});
                }
            }
            Check(outside, "basin floor has a real walkable route through its enclosing rim to outside land");
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial == 0, "basin retains complete cliff pieces");
            CheckHeightRange(*map);
        }
    }

    void MajorPlateauBasins()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(987654u,0,100);
        cfg.connectivity = 100;
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"the major basin fixture has full native terrain art");
        map->waterAmount_ = 0;
        map->baseLevel_ = 0;
        ForCells(*map,[&](MapCell* c,int x,int y) {
            c->IsoTileTypeIndex = c->Height = c->SlopeIndex = 0;
            c->Level = 4;
            c->OverlayTypeIndex = -1;
            map->WorkAt(x,y) = WorkCell();
        });
        const auto before = map->CaptureTerrainConnections();
        map->PlacePlateauBasins(RandomMapGenerator::PlateauBasinPass::Decoration);
        const auto after = map->CaptureTerrainConnections();
        const auto proof = CheckScene(after);
        Check(proof.HardErrors() == 0,"a major interior basin fits complete native walls and ramp art");
        const WheelNetwork walk(after,map->OccupiedLandCells(after),false,false);
        std::map<int,int> floor;
        std::set<int> exterior;
        for (const auto& [at,cell] : after.cells) {
            const int component = walk.Component(at);
            if (component < 0 || after.shapes.count(cell.tile)) continue;
            if (!cell.level && !cell.ramp) ++floor[component];
            if (cell.level == 4 && !cell.ramp && before.cells.at(at).level == 4) exterior.insert(component);
        }
        Check(std::any_of(floor.begin(),floor.end(),[&](const auto& entry) {
            return entry.second >= 52 && exterior.count(entry.first);
        }),"the native ramp reaches the substantial lowered floor from the original plateau");
    }

    void LargePlateauPond()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(987654u,0,100);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.connectivity = 100;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"the pond fixture has full native terrain art");
        map->waterAmount_ = 50;
        map->baseLevel_ = 0;
        const int division = (map->size_.mapWidth+map->size_.mapHeight)/2;
        ForCells(*map,[&](MapCell* c,int x,int y) {
            c->IsoTileTypeIndex = c->Height = c->SlopeIndex = 0;
            c->Level = 8;
            c->OverlayTypeIndex = -1;
            map->WorkAt(x,y) = WorkCell();
            // One physical highland with two independently editable shelves.
            if (x == division) map->protectedLandRouteCells_.emplace(x,y);
        });
        const auto before = Fingerprint(*map);
        map->PlacePlateauBasins(RandomMapGenerator::PlateauBasinPass::PlanWater);
        Check(Fingerprint(*map) == before,"the pond survey leaves the live height field available for road planning");
        Check(map->plannedPlateauBasinEdits_.size() >= 300,"the height phase reserves the native floor and wet rim");
        map->PublishPlannedPlateauBasins();
        const auto terrain = map->CaptureTerrainConnections();
        Check(CheckScene(terrain).HardErrors() == 0,"the large pond has legal wet walls and shoreline");
        const auto water = LabelWaterSurface(terrain,4);
        Check(std::count(water.begin(),water.end(),1) >= 300
            && std::none_of(water.begin(),water.end(),[](int id) { return id > 1; }),
            "one large wet basin serves the whole highland even when a reserved route splits the editable shelves");
        Check(map->plateauPondWater_.size() >= 300,"paving receives the committed pond at its actual floor elevation");
        for (const auto at : map->protectedLandRouteCells_)
            if (at.first == division) Check(terrain.cells.at(at).level == 8,"the basin preserves the reserved route");
    }

    void PlateauWidth()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        const int x = map->size_.mapWidth, y = map->size_.mapHeight;
        for (int neck : {1, 2, 7})
        {
            std::vector<std::pair<MapCell*, int>> proposed;
            for (int dy = -7; dy <= 7; ++dy)
            for (int dx = -20; dx <= 20; ++dx)
                if (std::abs(dx) >= 6 || (dy >= -neck / 2 && dy < (neck + 1) / 2))
                    proposed.emplace_back(map->GetCellAt(x + dx, y + dy), 4);
            const uint64_t before = Fingerprint(*map);
            Check(map->PlateauWidthFits(proposed) == (neck == 7),
                  "plateau generation rejects thin necks but retains broad connected platforms");
            Check(Fingerprint(*map) == before, "width rejection does not alter terrain or paint replacement tiles");
        }
        for (int inner : {9, 16})
        {
            std::vector<std::pair<MapCell*, int>> arc;
            for (int dy = -18; dy <= 18; ++dy)
            for (int dx = -18; dx <= 18; ++dx)
            {
                const int radius2 = dx * dx + dy * dy;
                if (radius2 <= 18 * 18 && radius2 >= inner * inner && dx <= 8)
                    arc.emplace_back(map->GetCellAt(x + dx, y + dy), 4);
            }
            Check(map->PlateauWidthFits(arc) == (inner == 9),
                  "wide crescent remains available while a two-cell crescent is rejected before placement");
        }
    }

    void CliffFootOverlap()
    {
        for(int theater:TestTheaters())
        for (int mark : {-1, 0, 1})
        {
            auto map = std::make_unique<RandomMapGenerator>(); Prepare(*map, 42, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            MapCell* shared = map->GetCellAt(x, y + 1);
            shared->IsoTileTypeIndex = map->shoreTileIndex_ + 11;
            shared->Level = 0; shared->Height = 0;
            map->WorkAt(x, y + 1).data[14] = mark;
            map->currentBuildingType_ = map->shoreTileIndex_ + 5;
            map->SetFoundationCenter({static_cast<int16_t>(x), static_cast<int16_t>(y)});
            bool placed = true;
            const auto before = Fingerprint(*map);
            Check(!map->PlaceIsoTile(0, 0, 0, -1, &placed, 0) && !placed,
                  "different cliff feet cannot share a facade cell even at the same level");
            Check(Fingerprint(*map) == before, "conflicting cliff-foot placement is atomic for every region mark");
            Check(map->cliffStamps_.empty(), "rejected cliff footprint leaves no partial stamp records");
        }
    }

    void CornerFootClassification()
    {
        for (int base : {4, 8})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [&](MapCell* c, int, int) {
                c->Level = 0; c->IsoTileTypeIndex = 0; c->SlopeIndex = 0; c->Height = 0;
            });
            const int tile = map->shoreTileIndex_ + 21;
            auto* wall = map->GetCellAt(x, y);
            wall->IsoTileTypeIndex = tile; wall->Height = 0; wall->Level = base + 4;
            auto* foot = map->GetCellAt(x + 1, y);
            foot->IsoTileTypeIndex = tile; foot->Height = 1; foot->Level = base;
            auto* ramp = map->GetCellAt(x + 2, y);
            ramp->IsoTileTypeIndex = map->rampBaseIndex_; ramp->SlopeIndex = 1; ramp->Level = base - 3;
            Check(map->CliffSubCellZ(22, 0) == 4 && map->CliffSubCellZ(22, 1) == 0,
                  "C22 wall and foot are distinguished by measured footprint offsets");
            map->RemoveCliffsOverRamps();
            Check(wall->IsoTileTypeIndex == tile && wall->Height == 0
                && foot->IsoTileTypeIndex == tile && foot->Height == 1 && foot->Level == base,
                "a high-altitude C22 foot beside a low ramp does not flatten its matching corner into C13");
            CheckHeightRange(*map);
        }
    }

    void CornerRampTopSeams()
    {
        for (int level : {4, 8, 12})
        for (bool seam : {false, true})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [&](MapCell* c, int, int) {
                c->Level = level - 4; c->IsoTileTypeIndex = 0; c->SlopeIndex = 0; c->Height = 0;
            });
            for (int dx = -1; dx <= 1; ++dx) map->GetCellAt(x + dx, y - 1)->Level = level;
            auto* wall = map->GetCellAt(x, y);
            wall->IsoTileTypeIndex = map->shoreTileIndex_ + 21; wall->Height = 0; wall->Level = level;
            auto* foot = map->GetCellAt(x + 1, y);
            foot->IsoTileTypeIndex = wall->IsoTileTypeIndex; foot->Height = 1; foot->Level = level - 4;
            auto* body = map->GetCellAt(x, y + 1);
            body->IsoTileTypeIndex = map->rampBaseIndex_; body->SlopeIndex = 1; body->Level = level - 3;
            const int mock = map->cliffRampsIndex_;
            if (map->tileCellAttrs_.size() <= static_cast<size_t>(mock)) map->tileCellAttrs_.resize(mock + 1);
            TileCellAttr attr{}; attr.hasFrame = true; attr.terrainType = 13;
            attr.rampType = 2; attr.cellsInX = attr.cellsInY = 1;
            map->tileCellAttrs_[mock] = {attr};
            auto* top = map->GetCellAt(x - 1, y);
            top->IsoTileTypeIndex = mock; top->Height = 0; top->SlopeIndex = 2;
            top->Level = seam ? level - 1 : level - 2;
            Check(map->HasRampTopSeam(x, y, level, 0, 1) == seam,
                  "only a real shared facade vertex at wall height protects a corner ramp seam");
            Check(map->IsCliffWallRiding(x, y, level) == !seam,
                  "side ramp-top join preserves C22 while a genuine front-body ride is still removed");
            map->RemoveCliffsOverRamps();
            Check(seam ? wall->IsoTileTypeIndex == map->shoreTileIndex_ + 21
                       : wall->IsoTileTypeIndex == 0,
                  "final cleanup preserves the corner facade at its true ramp-top connection");
            Check(top->IsoTileTypeIndex == mock && body->IsoTileTypeIndex == map->rampBaseIndex_,
                  "corner repair never overwrites top or body ramp art");
            CheckHeightRange(*map);
        }
    }

    void SurvivingCliffColumns()
    {
        for(int theater:TestTheaters())
        for (int slot : {5, 6, 7})
        for (int base : {0, 4, 8})
        for (int blocked : {0, 1})
        for (int stage : {0, 1, 2})
        {
            if (stage == 2 && base == 0) continue;
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            const int tile = map->shoreTileIndex_ + slot - 1;
            ForCells(*map, [&](MapCell* c, int, int) {
                c->Level = base; c->IsoTileTypeIndex = 0; c->Height = 0; c->SlopeIndex = 0;
            });
            for (int dx = -3; dx <= 4; ++dx)
                map->GetCellAt(x + dx, y - 1)->Level = base + 4;
            map->GetCellAt(x - 1, y)->Level = base + 4;
            map->GetCellAt(x + 2, y)->Level = base + 4;
            const int survivor = 1 - blocked;
            const int rampTile = map->slopeSetPiecesIndex_;
            for (int row = 0; row < 2; ++row)
            for (int col = 0; col < 2; ++col)
            {
                auto* c = map->GetCellAt(x + col, y + row);
                if (stage != 0)
                {
                    c->IsoTileTypeIndex = tile;
                    c->Height = static_cast<uint8_t>(col + row * 2);
                    c->Level = base + (row ? 0 : 4);
                }
                if (col == blocked && (stage != 2 || row == 1))
                {
                    c->IsoTileTypeIndex = rampTile;
                    c->Height = 0;
                    c->Level = base;
                }
                if (stage == 1)
                    map->cliffStamps_.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y),
                        static_cast<int16_t>(x + col), static_cast<int16_t>(y + row),
                        static_cast<uint8_t>(slot), static_cast<uint8_t>(col + row * 2),
                        static_cast<int8_t>(row ? 0 : 4), static_cast<uint8_t>(col != blocked)});
            }
            if (stage == 0)
                Check(map->TrimCliffPieceForRamp(map->GetCellAt(x, y), slot) == 2,
                      "ramp trim retains exactly one complete diagonal wall strip");
            else if (stage == 1)
                map->RepairCliffPieces();
            else
            {
                Check(map->IsCliffWallRiding(x + blocked, y, base + 4),
                      "final cleanup fixture has a wall over the low ramp body");
                Check(!map->IsCliffWallRiding(x + survivor, y, base + 4),
                      "final cleanup fixture preserves the neighboring wall");
                map->RemoveCliffsOverRamps();
                Check(map->GetCellAt(x + blocked, y)->Level == base,
                      "removing the riding wall restores its ground height");
            }
            const auto* top = map->GetCellAt(x + survivor, y);
            const auto* foot = map->GetCellAt(x + survivor, y + 1);
            Check(top->IsoTileTypeIndex == map->shoreTileIndex_ + 7 && top->Height == 0
                && top->Level == base + 4 && foot->IsoTileTypeIndex == top->IsoTileTypeIndex
                && foot->Height == 1 && foot->Level == base,
                "either surviving side retains C8 diagonal artwork rather than C39 and a flat cap");
            Check(map->GetCellAt(x + blocked, y + 1)->IsoTileTypeIndex == rampTile,
                  "surviving column repair never overwrites the adjacent ramp");
            CheckHeightRange(*map);
        }
    }

    void RampCornerReference()
    {
        const auto path=rampDir.parent_path().parent_path().parent_path()
            / "MapGenerator" / "Tests" / "Fixtures" / "838361234-ramp-corner.txt";
        for(int datum : {0,4})
        {
            std::ifstream input(path);int width=0,height=0,base=0;
            Check(static_cast<bool>(input>>width>>height>>base),"real ramp corner patch is available");
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(838361234u);
            cfg.overrideMapWidth=width;cfg.overrideMapHeight=height;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"ramp corner reference initializes");LoadRampAttrs(*map);
            ForCells(*map,[&](MapCell*c,int,int){c->Level=datum;c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;});
            int x,y,t,h,l,slope,e;
            while(input>>x>>y>>t>>h>>l>>slope>>e) {
                auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=static_cast<uint8_t>(h);
                c->Level=l+datum;c->SlopeIndex=static_cast<uint8_t>(slope);
            }
            std::vector<std::pair<MapCell*,MapCell>> ramps;
            ForCells(*map,[&](MapCell*c,int,int){if(map->IsRampArtCell(c))ramps.emplace_back(c,*c);});
            map->RepairRampCliffCorners();
            const auto*a=map->GetCellAt(48,88),*b=map->GetCellAt(49,88),*c=map->GetCellAt(50,88);
            Check(a->IsoTileTypeIndex==map->shoreTileIndex_+25 && a->Level==datum+4
                && b->IsoTileTypeIndex==map->shoreTileIndex_+21 && b->Height==0 && b->Level==datum+4
                && c->IsoTileTypeIndex==b->IsoTileTypeIndex && c->Height==1 && c->Level==datum,
                "reference image 4 is C26, C22 wall and C22 foot above the flat ramp lip");
            for(const auto& r:ramps) Check(r.first->IsoTileTypeIndex==r.second.IsoTileTypeIndex
                && r.first->Height==r.second.Height && r.first->Level==r.second.Level && r.first->SlopeIndex==r.second.SlopeIndex,
                "corner extension preserves every ramp subcell");
            const auto before=Fingerprint(*map);map->RepairRampCliffCorners();
            Check(Fingerprint(*map)==before,"ramp corner extension is idempotent");
            map->RemoveCliffsOverRamps();map->RecalculateCellAttributes();
            Check(b->IsoTileTypeIndex==map->shoreTileIndex_+21 && b->Height==0 && c->Height==1,
                "the legal ramp corner survives cleanup and attribute recalculation");
            CheckHeightRange(*map);
        }
    }

    void MissingRampCapReference()
    {
        const auto path=rampDir.parent_path().parent_path().parent_path()
            / "MapGenerator" / "Tests" / "Fixtures" / "869003296-ramp-cap.txt";
        for(int datum:{0,4})for(bool transpose:{false,true})
        {
            std::ifstream input(path);int width=0,height=0,base=0;
            Check(static_cast<bool>(input>>width>>height>>base),"reported missing corner patch is available");
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(869003296u);
            cfg.overrideMapWidth=width;cfg.overrideMapHeight=height;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"missing corner reference initializes");LoadRampAttrs(*map);
            ForCells(*map,[&](MapCell*c,int,int){c->Level=datum;c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;});
            int x,y,t,h,l,slope,e;
            while(input>>x>>y>>t>>h>>l>>slope>>e) {
                auto*c=map->GetCellAt(transpose?y:x,transpose?x:y);
                // Only the local shared-edge fixture needs transposition.
                if(transpose) {
                    if(t==map->shoreTileIndex_+21)t=map->shoreTileIndex_+1;
                    if(slope==3){slope=4;t=map->rampBaseIndex_+3;}
                }
                c->IsoTileTypeIndex=t;c->Height=static_cast<uint8_t>(h);
                c->Level=l+datum;c->SlopeIndex=static_cast<uint8_t>(slope);
            }
            if(transpose) {
                // The north lip's artwork becomes the west lip with flat east edge.
                auto*c=map->GetCellAt(102,60);c->IsoTileTypeIndex=map->rampBaseIndex_;
                c->Height=0;c->SlopeIndex=1;c->Level=datum+3;
            }
            const int cx=transpose?103:60,cy=transpose?60:103;
            std::vector<std::pair<MapCell*,MapCell>> ramps;
            ForCells(*map,[&](MapCell*c,int,int){if(map->IsRampArtCell(c))ramps.emplace_back(c,*c);});
            auto* lip=map->GetCellAt(transpose?cx-1:cx,transpose?cy:cy-1);
            const int savedLevel=lip->Level;lip->Level++;
            map->RepairRampCliffCorners();
            Check(map->GetCellAt(cx,cy)->IsoTileTypeIndex==0,"nearby ramp at a mismatched shared height cannot justify a cap");
            lip->Level=savedLevel;
            map->RepairRampCliffCorners();auto*c=map->GetCellAt(cx,cy);
            Check(c->IsoTileTypeIndex==map->shoreTileIndex_+(transpose?38:39) && c->Level==datum+4,
                "reported gap receives the exact C39/C40 upper corner");
            for(const auto&r:ramps)Check(r.first->IsoTileTypeIndex==r.second.IsoTileTypeIndex
                && r.first->Height==r.second.Height && r.first->Level==r.second.Level,
                "missing cap repair preserves ramp cells");
            if(!transpose && datum==0) {
                const auto dir=rampDir.parent_path().parent_path().parent_path()/"MapGenerator"/"Release"/"FlowQA";
                std::ofstream dump(dir/"869003296-cap-fixed.txt");
                ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            }
            const auto hash=Fingerprint(*map);map->RepairRampCliffCorners();
            Check(hash==Fingerprint(*map),"missing cap repair is idempotent");
            map->RemoveCliffsOverRamps();map->RecalculateCellAttributes();
            Check(c->IsoTileTypeIndex==map->shoreTileIndex_+(transpose?38:39),"cap survives final slope cleanup");

        }
    }

    void LongCliffRoutes()
    {
        auto map=std::make_unique<RandomMapGenerator>();
        Prepare(*map,20261202u);
        LoadTheaterFixture(*map,0);
        map->baseLevel_=0;
        map->config_.connectivity=100;
        const int x=map->size_.mapWidth,y=map->size_.mapHeight;
        map->regions_.clear();
        map->regionIdCounter_=0;
        ForCells(*map,[&](MapCell* cell,int cx,int cy) {
            const int layer=cx<x-36 ? 0 : cx<x-9 ? 1 : cx<x+26 ? 2 : 3;
            cell->IsoTileTypeIndex=0;
            cell->Height=cell->SlopeIndex=0;
            cell->Level=4*layer;
            cell->OverlayTypeIndex=-1;
            map->WorkAt(cx,cy).data[14]=layer;
        });
        int id=0;
        for (int dx : {-41,-20,0,32}) {
            const auto* region=map->CreateRegionRecord(map->GetCellAt(x+dx,y)->MapCoords);
            Check(region && region->id==id++,"the fixture has one changed height per connected plane");
        }
        map->config_.slopeDensity=0;
        const auto original=Fingerprint(*map);
        map->PlaceLongCliffRoutes();
        Check(Fingerprint(*map)==original && map->rampTransactions_.empty(),
            "zero slope density leaves the existing surfaces alone");
        map->config_.slopeDensity=100;
        map->PlaceLongCliffRoutes();
        Check(map->rampTransactions_.size()==1 && map->placedRamps_.size()==3,
            "three separate four-level native slopes can make one twelve-level route");
        if (map->rampTransactions_.empty()) return;
        const auto& route=map->rampTransactions_.front();
        Check(route.level==12 && route.linked.size()==2 && !route.landings.empty(),
            "the grade keeps its real connecting landings and rolls back as one unit");
        Check(std::all_of(route.landings.begin(),route.landings.end(),[&](auto at) {
            const auto* cell=map->GetCellAt(at.first,at.second);
            return cell && (cell->Level==4 || cell->Level==8) && cell->SlopeIndex==0;
        }),"the intermediate route traverses intact landings on the real terrain");
    }

    void EarlyContourPlan()
    {
        {
            const auto readsAsSimple = [](int length, int wavePercent) {
                const MapGenControls::WaveRange wave(wavePercent,.30);
                const MapGenMacroContour::FitLimits limits(wave.detail);
                const std::vector<MapGenMacroContour::Point> straight{{0.,0.},{double(length),0.}};
                return MapGenMacroContour::Measure(straight,[](double,double) { return true; },false,limits).peak > 0.;
            };
            Check(!readsAsSimple(11,100) && readsAsSimple(12,100) && !readsAsSimple(30,50) && !readsAsSimple(30,0)
                && readsAsSimple(44,50) && !readsAsSimple(44,0) && readsAsSimple(60,0),
                "the same clear straight is surveyed from 12, 40 or 54 cells as the slider changes");
        }
        std::set<double> amplitudes,frequencies;
        for (uint32_t seed=1;seed<=64;++seed) {
            const MapGenLandformOutline::LocalVariation profile(seed),repeat(seed);
            for (int station : {0,20,40,60,80}) {
                const auto local=profile.At(station),fixed=repeat.At(station);
                Check(local.amplitude>=0. && local.amplitude<=1. && local.frequency>=0. && local.frequency<=1.,
                    "both local contour multipliers stay in the zero-to-one interval");
                Check(local.amplitude==fixed.amplitude && local.frequency==fixed.frequency && local.phase==fixed.phase,
                    "the same segment keeps both controls and phase in a replay");
                amplitudes.insert(local.amplitude);
                frequencies.insert(local.frequency);
            }
        }
        Check(amplitudes.size()>300 && frequencies.size()>300 && amplitudes!=frequencies
            && *amplitudes.begin()<.10 && *frequencies.begin()<.10,
            "amplitude and frequency are independent draws and include quiet and slow reaches");
        {
            using MapGenLandformOutline::LocalVariation;
            const LocalVariation profile(20261202u),closed(20261202u,93.75);
            const LocalVariation quiet(20261202u,93.75,0.),half(20261202u,93.75,.5);
            for (double station : {-20.,0.,17.75,20.,60.,93.75,125.}) {
                const auto full=closed.At(station),mid=half.At(station),off=quiet.At(station);
                Check(mid.amplitude==full.amplitude*.5 && mid.frequency==full.frequency*.5 && mid.phase==full.phase*.5,
                    "the map wave setting scales local amplitude, rate and accumulated phase together");
                Check(off.amplitude==0. && off.frequency==0. && off.phase==0.,
                    "zero map wave disables the local waveform");
            }
            const MapGenLandformOutline::LandformWarp noWarp(40.,150.,20261202u,0.);
            Check(noWarp.At(8.,-22.)==std::make_pair(8.,-22.),
                "zero map wave disables all material-coordinate shifts");
            constexpr double step=.0001;
            for (int i=-3;i<=5;++i) {
                const double station=i*LocalVariation::Spacing;
                const auto left=profile.At(station-step),at=profile.At(station),right=profile.At(station+step);
                Check(left.phase<=at.phase && at.phase<=right.phase
                    && std::abs((right.phase-left.phase)/(2*step)-at.frequency)<1e-7
                    && std::abs(left.amplitude-right.amplitude)<1e-7,
                    "both sides of a twenty-cell knot meet while the local rate advances the phase");
                if (i>=0) {
                    const auto peer=profile.At(station+LocalVariation::Spacing);
                    const auto middle=profile.At(station+10.);
                    Check(at.amplitude!=peer.amplitude && at.frequency!=peer.frequency,
                        "successive reaches on a single contour draw new multipliers");
                    Check(at.gain==middle.gain && middle.amplitude>=at.amplitude && middle.frequency>=at.frequency,
                        "a short accent stays inside its twenty-cell slider interval");
                    std::printf("CONTOUR-VARIATION station=%.0f amplitude=%.3f frequency=%.3f\n",
                        station,at.amplitude,at.frequency);
                }
            }
            const auto start=closed.At(0.),end=closed.At(93.75);
            bool briefChange=false,sustainedChange=false;
            for(int seed=1;seed<=12;++seed) {
                const LocalVariation bank(seed);
                int busy=0;
                for(int s=-120;s<160;++s) {
                    const auto here=bank.At(s),left=bank.At(s-step),right=bank.At(s+step);
                    Check(std::abs((right.phase-left.phase)/(2.*step)-here.frequency)<3e-6
                        && here.amplitude<=here.gain+1e-8 && here.frequency<=here.gain+1e-8,
                        "both continuous bands and local accents obey the gain and integrated rate");
                    busy=here.amplitude>.68 && here.frequency>.68 ? busy+1 : 0;
                    sustainedChange|=busy>=24;
                    const auto before=bank.At(s-6),after=bank.At(s+6);
                    briefChange|=before.amplitude<.3 && after.amplitude<.3 && here.amplitude>.62
                        && std::abs(before.course-after.course)>.25;
                }
            }
            Check(briefChange && sustainedChange,"short offsets and continuously active terrain both occur");
            Check(start.course==end.course && std::abs(closed.At(93.75-step).course-end.course)<1e-5,
                "a continuing lateral offset closes at the physical start of an island");
            const auto after=closed.At(93.75+step),before=closed.At(93.75-step);
            Check(start.amplitude==end.amplitude && start.frequency==end.frequency
                && std::abs((after.phase-before.phase)/(2*step)-start.frequency)<1e-7,
                "multipliers match across the join of a closed contour and phase remains continuous");
        }
        using namespace MapGenConnections;
        const auto risk = [](const std::vector<MapGenMacroContour::Point>& path) {
            double worst=0;
            MapGenMacroContour::Survey(path,false,[&](double,double,double r) {worst=(std::max)(worst,r);});
            return worst;
        };
        Check(risk({{0,0},{10,0}})==0 && risk({{0,0},{30,0}})==0
            && risk({{0,0},{48,0}})>2.5,
            "isolated short models are observations; a long straight ranks on its full length");
        Check(risk({{0,0},{19,0},{20,-1},{30,-1}})>.95
            && risk({{0,0},{9,0},{10,-1},{19,-1}})==0,
            "a small offset between two traced long arms does not reset their length");
        Check(risk({{0,0},{10,0},{10,10}})>.32,
            "two short arms sharing a right angle qualify as one planning site");
        Check(risk({{0,0},{10,0},{10,30}})>1.1,
            "an unequal-arm elbow uses the full span of both arms for priority");
        bool displacedPivot=false;
        MapGenMacroContour::SurveyStations({{0,0},{13,0},{13,15}},false,
            [&](double x,double y,int span,double strength,double station) {
                if(span>=24 && strength>.45 && std::hypot(x-13,y)<1.5 && std::abs(station-13)<1.5)
                    displacedPivot=true;
            });
        Check(displacedPivot,"unequal arms identify their shared native vertex between the fixed window fractions");
        // A native bank starts just 9.5 smoothed cells before the bend. Its
        // first arm and the return arm have nonuniform port spacing. The
        // nearest integer station misses the high-confidence shared turn.
        std::vector<MapGenMacroContour::Point> clippedBank{{0,0},{-.5,.5},{-1.5,2.5},{-3,4},
            {-3.5,4.5},{-5,6},{-5.5,6.5},{-5.5,8.5},{-4.5,10.5},{-4.5,11.5},
            {-3.5,13.5},{-3.5,14.5},{-3.5,16.5},{-3,17},{-2,17}};
        for(int direction=0;direction<2;++direction) {
            bool boundaryCorner=false;
            MapGenMacroContour::SurveyStations(clippedBank,false,[&](double x,double y,int span,double strength,double) {
                if(span>=19 && strength>.37 && std::hypot(x+5.4,y-7.6)<.5) boundaryCorner=true;
            });
            Check(boundaryCorner,"an open end retains a confirmed half-cell corner in both traversal directions");
            std::reverse(clippedBank.begin(),clippedBank.end());
        }
        std::vector<MapGenMacroContour::Point> arc;
        for (int i=0;i<=64;++i) arc.emplace_back(20*std::cos(i*.025),20*std::sin(i*.025));
        Check(risk(arc)==0,"a local thirty-two cell circular bend is ordinary terrain");
        arc.clear();
        for(int i=0;i<=100;++i) arc.emplace_back(30*std::cos(i*.023),30*std::sin(i*.023));
        Check(risk(arc)>4.,"a sustained circular sweep is measured beyond thirty cells");
        // The excursion adds arc length and can shift the second shoulder in
        // distance-parameter space. Only a return to the same geometric
        // support should qualify; parallel steps and lasting turns must not.
        for(bool circular:{false,true}) for(int width:{4,6,8}) for(int after:{0,1,2}) {
            using MapGenMacroContour::Vector;
            const auto base=[&](double s,double offset)->Vector {
                if(!circular) return {s,offset};
                return {(30-offset)*std::sin(s/30),30-(30-offset)*std::cos(s/30)};
            };
            const int left=width==4?15:width==6?19:25,right=width==4?15:width==6?23:27;
            std::vector<MapGenMacroContour::Point> trace;
            for(int i=-2*left;i<=2*(width+right);++i) {
                const double s=i*.5,f=std::clamp(s/width,0.,1.),u=3.141592653589793*f;
                const double bump=2.65*std::pow(std::sin(u),2)*(1.+.22*std::sin(2*u));
                auto p=base(s,bump+(after==1?2.3*f:0.));
                if(after==2 && s>width) p=base(width,0)+(p-base(width,0))*std::polar(1.,.43);
                trace.emplace_back(p.real(),p.imag());
            }
            for(int direction=0;direction<2;++direction) {
                Check((risk(trace)>1.)==(after==0),
                    "long shoulders must resume the same line or circle beyond a brief local excursion");
                std::reverse(trace.begin(),trace.end());
            }
        }
        std::vector<MapGenMacroContour::Point> gradual{{0,0},{12,0}};
        for(int i=1;i<=32;++i) {
            const double turn=i*1.5707963267948966/32.;
            gradual.emplace_back(12.+9.*std::sin(turn),9.-9.*std::cos(turn));
        }
        gradual.emplace_back(21,21);
        Check(risk(gradual)==0,"a smooth quarter-turn connecting two straight arms is retained");
        std::vector<MapGenMacroContour::Point> teeth{{0,0},{6,0},{10,4},{16,4},{20,8}};
        Check(risk(teeth)==0,"two short angular steps do not establish a repeated cadence");
        teeth.insert(teeth.end(),{{26,8},{30,12}});
        Check(risk(teeth)>1.25,"three translated short motifs are one substantial reach");
        Check(!MapGenMacroContour::PlausibleFit(.842,50) && MapGenMacroContour::PlausibleFit(.36,20),
            "a long weak fit cannot outrank a convincing shorter model");
        {
            // Nine equal-distance samples on a ten-cell shore. Its first
            // shoulder turns, while most of the strip follows a shallow line.
            // The independent all-station fit is 84/100 on the original chain.
            using MapGenMacroContour::Vector;
            const std::array<Vector,9> shoulder{{{0,0},{.91,-.85},{2.06,-1.21},{3.19,-.69},
                {4.36,-.28},{5.61,-.23},{6.86,-.26},{8.11,-.27},{9.32,0}}};
            Check(MapGenMacroContour::SimpleRisk(shoulder,10)>.72,
                "a varying native shoulder still fits the overall straight bank");
            auto meander=shoulder;
            for(size_t i=0;i<meander.size();++i)
                meander[i]={double(i),2.*std::sin(i*1.22)};
            Check(MapGenMacroContour::SimpleRisk(meander,10)<.65,
                "a reach that changes its bearing repeatedly has a low single-curve fit");
        }
        {
            using namespace MapGenMacroContour;
            const std::vector<MapGenMacroContour::Point> straight{{0,0},{20,0},{40,0}};
            const auto centered=Measure(straight,[](double,double) {return true;});
            const auto entire=MeasureEdit({},straight,{20,0});
            const auto remote=MeasureEdit({},straight,{20,20});
            Check(std::abs(centered.peak-entire.peak)<1e-8 && entire.centralPeak>0
                && remote.centralPeak==0 && remote.peak==entire.peak,
                "the full affected reach is measured separately from the original defect center");
            const NativeChain ramp{{{0,0},{4,0},{6,2},{8,2},{10,0},{14,0},{20,0}},false};
            const std::vector<MapGenMacroContour::Point> reverseStrip{{14,0},{10,0}};
            const auto location=Locate(ramp,reverseStrip);
            const auto surrounding=Context(ramp,location).With(reverseStrip);
            Check(location.reversed && std::equal(surrounding.begin(),surrounding.end(),ramp.points.rbegin(),ramp.points.rend()),
                "a replacement can score the true middle tread and opposite flank in reverse order");
            NativeChain ring{{{0,0},{8,0},{8,8},{0,8}},true};
            const std::vector<MapGenMacroContour::Point> old{{8,0},{0,0},{0,8}}, revised{{8,0},{4,-2},{-2,3},{0,8}};
            const auto seam=Locate(ring,old);
            Check(seam.first==3 && seam.reversed && Context(ring,seam).closed,"a ring seam retains closed-loop context");
            Replace(ring,seam,revised);
            Check(Locate(ring,old).first<0 && Locate(ring,revised).first>=0 && ring.points.size()==5,
                "the next proposal reads the accepted geometry across the original seam");
            Check(Locate(ring,{{8,1},{0,1},{0,9}}).first<0,"nearby parallel coordinates cannot borrow this chain");
        }

        // These edits have identical area and identical boundary pixels. A
        // boundary-only comparison would miss the isolated upper island or
        // the changed connection between two outlets on the crop boundary.
        std::vector<uint8_t> mask(49);
        for(int x=0;x<7;++x) mask[21+x]=1;
        const auto connected=MapGenContours::RimConnectivity(mask,7,7);
        auto cut=mask;
        cut[24]=0;cut[10]=1;
        Check(connected!=MapGenContours::RimConnectivity(cut,7,7),
            "equal area cannot hide a broken path across the edited band");
        std::vector<uint8_t> noIsland(49),island=noIsland;
        island[24]=1;
        Check(MapGenContours::RimConnectivity(noIsland,7,7)!=MapGenContours::RimConnectivity(island,7,7),
            "a new component completely inside a crop must be visible to the topology proof");

        // The movable join is expressed in map cells. The two sides must face
        // each other across the same edge and agree on the wet/high side.
        // Off-origin endpoints catch accidental absolute sample coordinates.
        struct Port { int x,y,dir,side; };
        {
            MapGenShorePath::SpliceHistory history;
            const MapGenShorePath::Arc old{{0,1,2},{0,1,0},0};
            history.Record(old,{{0,0},{1,0},{6,0},{8,0}},{{0,0},{1,0},{4,0},{8,0}},{1,0,1},3);
            Check(history.Current(1,1)==std::make_pair(4,0) && history.Current(0,1)==std::make_pair(3,0),
                "each original station follows its actual length and entry direction through a live splice");
            const MapGenShorePath::Arc reverse{{5,4},{0,1},0};
            history.Record(reverse,{{8,0},{4,0},{1,0}},{{8,0},{3,0},{1,0}},{1,0},6);
            Check(history.Current(1,1)==std::make_pair(7,1) && history.Current(1,0)==std::make_pair(7,0),
                "a queued neighbour can traverse two newly fitted paths in either direction");
        }
        {
            using namespace MapGenShorePath;
            struct Piece {int x,y,slot,base;};
            struct Tile {int tile;};
            std::vector<Piece> pieces;
            auto chain=std::make_shared<MapGenMacroContour::NativeChain>();
            ChangedNativeEdges changed;
            for(int i=0;i<=20;++i) {
                chain->points.emplace_back(i*2.,0.);
                if(i<20) pieces.push_back({i*2,0,0,4});
                if(i>6 && i<14) changed[chain.get()][EdgeKey({(i-1)*2.,0.},{i*2.,0.})]=i-1;
            }
            std::vector<MapGenMacroContour::NativeSite> sites{{{0,0},1.,{},chain}};
            const auto next=[&](int id,int end) {
                const int peer=id+(end?1:-1);
                return std::make_pair(peer>=0 && peer<20 ? peer : -1,end^1);
            };
            auto offers=ChangedWindows(sites,changed,pieces,std::array<Tile,1>{{{75}}},next,SpliceHistory{},42);
            Check(!offers.empty() && changed.empty() && sites.size()>1,
                "a newly fitted native strip that is still straight can produce a current, connected window");
            Check(std::all_of(sites.begin()+1,sites.end(),[](const auto& site) {
                return site.center.first>=12 && site.center.first<=26;
            }),"an untouched straight elsewhere on the same bank does not enter the second survey");
        }
        const Port start{100,100,3,1}, middle{106,100,3,1}, end{112,100,1,1};
        const Port exitPort{105,102,1,1}, entryPort{106,102,3,1};
        MapGenShorePath::Motifs samples;
        samples[MapGenShorePath::MotifBetween(start,exitPort,false)]={{{0,0,1,0},{4,2,2,1}}};
        const auto lastHalf=MapGenShorePath::MotifBetween(entryPort,end,false);
        samples[lastHalf]={{{0,0,3,0},{4,-2,4,1}}};
        const auto whole=MapGenShorePath::MotifBetween(start,end,false);
        const auto joined=MapGenShorePath::JoinObservedPaths(MapGenShorePath::ObservedJoints(samples),start,middle,end,1);
        const auto match=joined.find(whole);
        // Both halves have the same external port states. They also fit
        // in the opposite order, on the other side of the original bank.
        Check(match!=joined.end() && match->second.size()==2
            && std::any_of(match->second.begin(),match->second.end(),[](const auto& path) {
                return path.size()==4 && path[2].x==6 && path[2].y==2 && path[3].x==10 && path[3].y==0;
            }) && std::any_of(match->second.begin(),match->second.end(),[](const auto& path) {
                return path.size()==4 && path[2].x==7 && path[2].y==-2 && path[3].x==11 && path[3].y==0;
            }),
            "two native half paths meet at a displaced joint with translated origins");
        const auto unblocked=MapGenShorePath::JoinObservedPaths(MapGenShorePath::ObservedJoints(samples),
            start,middle,end,1,4.,[](const auto&,int dx,int dy) {
                return dx>0 && dy>0 ? std::numeric_limits<double>::infinity() : 0.;
            });
        const auto placed=unblocked.find(whole);
        Check(placed!=unblocked.end() && placed->second.size()==1 && placed->second[0][2].y==-2,
            "a blocked native half leaves the compatible shoulder on the other side available");
        auto wrong=entryPort;
        wrong.side=2;
        samples[MapGenShorePath::MotifBetween(wrong,end,false)]=samples.at(lastHalf);
        samples.erase(lastHalf);
        const auto mismatch=MapGenShorePath::JoinObservedPaths(MapGenShorePath::ObservedJoints(samples),start,middle,end,1);
        const auto incompatible=mismatch.find(whole);
        Check(incompatible==mismatch.end() || incompatible->second.empty(),
            "a matching joint position with an incompatible side cannot be joined");
        // A bend can turn through another native side and move its joint
        // along the chord as well as across it. Both outer ports stay fixed.
        const Port turnedExit{107,103,0,2}, turnedEntry{107,102,2,2};
        samples.clear();
        samples[MapGenShorePath::MotifBetween(start,turnedExit,false)]={{{0,0,1,0}}};
        samples[MapGenShorePath::MotifBetween(turnedEntry,end,false)]={{{0,0,3,0}}};
        const auto oblique=MapGenShorePath::JoinObservedPaths(MapGenShorePath::ObservedJoints(samples),start,middle,end,1);
        const auto turns=oblique.find(whole);
        Check(turns!=oblique.end() && turns->second.size()==1 && turns->second[0][1].x==7
            && turns->second[0][1].y==2,"derive the interior joint from reachable native strips");

        Snapshot initial;
        Shape water; water.kind=Kind::Water; initial.shapes[1]=water;
        for(int x=0;x<8;++x) initial.cells[{x,0}]={};
        auto plan=initial;
        for(int x=0;x<3;++x) plan.cells.at({x,0}).tile=1;
        for(int x=4;x<8;++x) plan.cells.at({x,0}).level=4;
        std::vector<ContourPatch> patches;
        RecordContourPatches(initial,plan,Domain::Shore,patches);
        RecordContourPatches(initial,plan,Domain::Cliff,patches);
        Check(patches.size()==2,"separate shore and cliff edits retain independent support");
        auto road=plan;
        road.cells.at({0,0}).tile=0;
        road.cells.at({5,0}).level=2;
        road.cells.at({5,0}).ramp=1;
        Check(ContourPatchRegression(road,patches).code.empty(),"a local landing and a half-height ramp can fit the plan");
        road.cells.at({1,0}).tile=0;
        const auto violation=ContourPatchRegression(road,patches);
        Check(violation.code=="contour_patch_lost" && violation.actual==1 && violation.expected==2,
            "filling a surveyed bay fails even when a different landform still survives");
        auto shifted=plan;
        shifted.baseLevel+=2;
        for(auto& e:shifted.cells) e.second.level+=2;
        Check(ContourPatchRegression(shifted,patches).code.empty(),"moving the entire map datum preserves a corrected shoulder");
        Check(!ContourPatchRegression(initial,patches).code.empty(),"replaying the superseded terrain fails final acceptance");
        auto flattened=plan;
        for(int x=4;x<8;++x) flattened.cells.at({x,0}).level=2;
        Check(!ContourPatchRegression(flattened,patches).code.empty(),"a flat middle plane erases the entire cliff");
    }

    void HistoricalRampPairs()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        Prepare(*map,913);
        const auto catalogue = map->CaptureTerrainConnections();
        const auto checkPair = [&](const auto& parts, bool offset, int roadSlope=0, int roadStation=0) {
            auto scene = Crop(catalogue,0,0,-1,-1);
            scene.mapWidth = scene.mapHeight = 0;
            const auto stamp = [&](int x,int y,int tile,int sub,int height,int slope) {
                return scene.cells.emplace(XY{x+96,y+96},Cell{tile,sub,scene.baseLevel+height,slope}).second;
            };
            Check(!parts.flanks.empty() && !parts.tread.empty(),"the assembled cliff ramp has two wings and a grade");
            for (const auto& flank : parts.flanks) for (const auto& f : scene.shapes.at(flank.tile).frames)
                Check(stamp(flank.x+f.x,flank.y+f.y,flank.tile,f.sub,f.z,f.ramp),"native ramp wings have exclusive frames");
            for (const auto& f : parts.tread)
                Check(stamp(f.x,f.y,map->rampBaseIndex_+f.ramp-1,0,f.z,f.ramp),"the inserted tread has a free cell");
            const auto audit = MapGenConnections::Check(scene);
            const auto pairs = NativeRampPairs(scene,audit.pieces,scene.baseLevel);
            Check(pairs.size()==1,"the exact surface connects opposite native wings");
            if (pairs.size()!=1) return;
            if (roadSlope) {
                // Three contiguous lanes must accept the same native paved
                // row at each of the four heights. Only the outer unpaved
                // treads turn the +2 line before it reaches each flank.
                for (int step=0;step<4;++step) for (int lane=4;lane<=6;++lane) {
                    const int along=step+roadStation;
                    const XY xy=roadSlope%2 ? XY{96+along,96+lane} : XY{96+lane,96+along};
                    const auto cell=scene.cells.find(xy);
                    Check(cell!=scene.cells.end() && cell->second.ramp==roadSlope
                        && cell->second.level==scene.baseLevel+(roadSlope>2 ? 3-step : step),
                        "each complete three-lane road row retains a common height and slope");
                }
                Check(CliffDirectionRuns(scene,audit).empty(),"shifted highway shoulders keep the complete +2 crossing within six cells");
                return;
            }
            if (offset) {
                const auto& a=parts.flanks[0]; const auto& b=parts.flanks[1];
                Check(a.x!=b.x && a.y!=b.y,"the tread-facing wing anchors can differ on both axes");
            }
            const auto tread = std::find_if(parts.tread.begin(),parts.tread.end(),[](const Frame& f) { return f.z==2; });
            if (tread != parts.tread.end()) {
                scene.cells.at({96+tread->x,96+tread->y}).ramp=0;
                scene.cells.at({96+tread->x,96+tread->y}).tile=0;
                Check(NativeRampPairs(scene,audit.pieces,scene.baseLevel).empty(),"an interrupted grade cannot join the wings");
            }
        };
        for (int slope=1; slope<=4; ++slope)
            for (int offset : {-2,-1,1,2})
                checkPair(NativeCliffRamp(map->slopeSetPiecesIndex_,map->rampBaseIndex_,slope,5,offset),true);
        for (int slope=1; slope<=4; ++slope) for (int offset : {-1,1})
            checkPair(NativeCliffRamp(map->slopeSetPiecesIndex_,map->rampBaseIndex_,slope,5,0,offset),false,slope,offset);
        for (const auto turn : {CliffTurn::SouthWest, CliffTurn::NorthWest, CliffTurn::NorthEast})
            checkPair(NativeCornerRamp(map->slopeSetPiecesIndex_,turn,{0,0},5,6),false);
    }

    void HandPlacedRampTreads()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        auto config=Config(913);
        config.overrideMapWidth=config.overrideMapHeight=80;
        if (!map->GenerateMapBody(config)) {
            Check(false,"the hand-placed fixtures use the source map dimensions");
            return;
        }
        auto background=map->CaptureTerrainConnections();
        for (auto& entry : background.cells) entry.second={};
        struct Example {
            const char* name;
            std::array<int,3> first,second;
            std::array<XY,10> centers;
        };
        const Example examples[]{
            {"corner",{100,106,391},{106,112,385},{{{102,108},{102,109},{102,110},{102,111},
                {103,111},{103,112},{104,112},{104,113},{105,113},{106,113}}}},
            {"staggered",{86,89,384},{90,81,387},{{{88,90},{89,89},{90,89},{90,88},
                {90,87},{90,86},{91,86},{91,85},{91,84},{91,83}}}},
        };
        for (const auto& example : examples) {
            auto scene=background;
            const auto path=std::string("MapGenerator/Tests/Fixtures/CliffRampReference/")+example.name+".state";
            std::ifstream fixture(path);
            int width,height;
            if (!(fixture >> width >> height >> scene.baseLevel) || width!=scene.mapWidth
                || height!=scene.mapHeight || scene.baseLevel!=0) {
                Check(false,"the hand-placed ramp fixture is readable");
                continue;
            }
            XY at;
            Cell cell;
            while (fixture >> at.first >> at.second >> cell.tile >> cell.sub >> cell.level) {
                const auto* attr=map->TileCellAttrAt(cell.tile,cell.sub);
                Check(attr && attr->hasFrame,"each hand-placed fixture cell has the original native frame");
                cell.ramp=attr ? attr->rampType : 0;
                scene.cells[at]=cell;
            }
            const auto audit=MapGenConnections::Check(scene);
            Check(audit.HardErrors()==0,"the hand-placed terrain has exact native seams");
            const auto isTarget=[&](const auto& pair) {
                const auto key=[](const Placement& p){return std::array{p.x,p.y,p.tile};};
                const auto first=key(audit.pieces[pair.first]);
                const auto second=key(audit.pieces[pair.second]);
                return (first==example.first && second==example.second)
                    || (first==example.second && second==example.first);
            };
            const auto paired=NativeRampPairs(scene,audit.pieces,scene.baseLevel);
            Check(std::count_if(paired.begin(),paired.end(),isTarget)==1,"both perpendicular ramp pictures connect on the real tread");
            const auto protectedTread=NativeRampTreadCells(scene);
            for (const auto center : example.centers) {
                const auto found=scene.cells.find(center);
                Check(found!=scene.cells.end() && found->second.level==scene.baseLevel+2,
                    "the crossing includes the actual cliff-bottom plus two cells");
                if (found!=scene.cells.end() && !scene.shapes.count(found->second.tile))
                    Check(protectedTread.count(center)==1,"relief preserves the ordinary cells on the proven crossing");
            }
            if (example.name==std::string_view{"staggered"}) {
                auto& tread=scene.cells.at({89,90});
                Check(tread.level==scene.baseLevel+1 && tread.ramp==15,"the original offset uses a two-level ordinary slope");
                Check(protectedTread.count({89,90})==1,"relief preserves the two-level connector between the measured centers");
                tread.tile=0;
                tread.ramp=0;
                const auto interrupted=NativeRampPairs(scene,audit.pieces,scene.baseLevel);
                Check(std::none_of(interrupted.begin(),interrupted.end(),isTarget),
                    "flat ground at the same altitude cannot replace the two-level junction");
            }
        }
    }

    void WindingCliffRampTreads()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        auto config=Config(913);
        config.overrideMapWidth=config.overrideMapHeight=80;
        if (!map->GenerateMapBody(config)) {
            Check(false,"the native winding ramp scenes initialize");
            return;
        }
        auto background=map->CaptureTerrainConnections();
        for (auto& entry : background.cells) entry.second={};
        const auto turn=[](const std::vector<XY>& line) {
            double sum=0;
            for (size_t i=2;i<line.size();++i) {
                const double ax=line[i-1].first-line[i-2].first,ay=line[i-1].second-line[i-2].second;
                const double bx=line[i].first-line[i-1].first,by=line[i].second-line[i-1].second;
                sum+=std::atan2(ax*by-ay*bx,ax*bx+ay*by);
            }
            return static_cast<int>(std::lround(sum*180/3.14159265358979323846));
        };
        for (const int angle : {270,360}) {
            auto source=background;
            std::ifstream file("MapGenerator/Tests/Fixtures/CliffRampReference/turn-"+std::to_string(angle)+".state");
            int width,height;
            if (!(file>>width>>height>>source.baseLevel) || width!=source.mapWidth || height!=source.mapHeight) {
                Check(false,"the updated hand-placed turn fixture is readable");
                continue;
            }
            XY at;
            Cell cell;
            while (file>>at.first>>at.second>>cell.tile>>cell.sub>>cell.level) {
                const auto* attr=map->TileCellAttrAt(cell.tile,cell.sub);
                Check(attr && attr->hasFrame,"real frames identify each ramp and intermediate height");
                cell.ramp=attr ? attr->rampType : 0;
                source.cells[at]=cell;
            }
            const auto proof=MapGenConnections::Check(source);
            const auto paths=NativeRampTreadPaths(source,proof.pieces);
            Check(paths.size()==1 && std::abs(turn(paths.front()))==angle,
                "the hand-placed ramp follows its measured cumulative turn, even when the end axes coincide");
        }

        for (int angle : {270,360}) {
            // A longer arc needs room to pass its earlier tread. The site
            // below supplies that space with complete native theatre wings.
            std::vector<XY> guide{{0,0},{5,0},{7,1},{7,6},{5,8},{0,8},{-4,7},{-5,5},{-5,0},{-5,-5}};
            if (angle==360) guide.insert(guide.end(),{{-4,-7},{1,-8},{3,-7},{7,-7}});
            int fitted=0;
            for (bool highOnLeft : {false,true}) {
                const auto ramp=NativeGuidedRamp(background,map->slopeSetPiecesIndex_,guide,highOnLeft);
                if (ramp.flanks.empty()) continue;
                auto trial=Crop(background,0,0,-1,-1);
                for (const auto& p : ramp.flanks)
                    for (const auto& f : trial.shapes.at(p.tile).frames)
                        trial.cells.emplace(XY{p.x+f.x,p.y+f.y},Cell{p.tile,f.sub,f.z,f.ramp});
                for (const auto& f : ramp.tread)
                    trial.cells.emplace(XY{f.x,f.y},Cell{f.ramp ? map->rampBaseIndex_+f.ramp-1 : 0,0,f.z,f.ramp});
                const auto actual=NativeRampTreadPaths(trial,ramp.flanks);
                if (actual.size()==1 && std::abs(turn(actual.front()))==angle) ++fitted;
            }
            std::printf("WINDING-RAMP degrees=%d fitted=%d\n",angle,fitted);
            Check(fitted>0,"a free-course solver builds a genuine multi-turn ramp from the guide");
        }
    }

    void RampFootprintTopology()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,42);LoadTheaterFixture(*map,0);
        const int x=map->size_.mapWidth,y=map->size_.mapHeight;
        for(bool transpose:{false,true}) {
            ForCells(*map,[&](MapCell*c,int cx,int cy) {
                const int u=transpose?cy-y:cx-x,v=transpose?cx-x:cy-y;
                c->Level=v<=0 || (std::abs(u)<=1 && v<=10)?4:0;
                c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;
            });
            const auto hash=Fingerprint(*map);
            const auto at=[&](int u,int v){return map->GetCellAt(x+(transpose?v:u),y+(transpose?u:v));};
            std::vector<MapCell*> required{at(0,-8),at(0,9)};
            Check(map->RampHighlandConnected(required),"existing highland tongue is connected through builder footprint");
            Check(hash==Fingerprint(*map),"ramp topology preview leaves terrain unchanged");
            for(int u=-4;u<=4;++u)for(int v=1;v<=4;++v)at(u,v)->Level=0;
            Check(!map->RampHighlandConnected(required),"actual ramp result cannot strand an outer highland tip");
            // A surviving high path inside the footprint is sufficient.
            for(int v=1;v<=4;++v)at(0,v)->Level=4;
            Check(map->RampHighlandConnected(required),"actual route through footprint remains valid");
        }
        ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Height=c->Level=c->SlopeIndex=0;c->OverlayTypeIndex=-1;c->AltFlags=0;});
        const int rampTile=map->slopeSetPiecesIndex_+1;
        const auto& attrs=map->tileCellAttrs_[rampTile];
        for(size_t sub=0;sub<attrs.size();++sub)if(attrs[sub].hasFrame) {
            auto* c=map->GetCellAt(x+static_cast<int>(sub)%attrs[sub].cellsInX,y+static_cast<int>(sub)/attrs[sub].cellsInX);
            c->IsoTileTypeIndex=rampTile;c->Height=static_cast<uint8_t>(sub);c->Level=attrs[sub].heightOffset;c->SlopeIndex=attrs[sub].rampType;
        }
        const auto unchanged=Fingerprint(*map);
        auto* wrong=map->GetCellAt(x+2,y+3);
        Check(!map->CliffFootprintFits(wrong,2,0),"a cliff cannot attach to the lower rock frame of R2");
        map->currentBuildingType_=map->shoreTileIndex_+1;map->SetFoundationCenter({static_cast<int16_t>(x+2),static_cast<int16_t>(y+3)});
        bool placed=true;
        Check(!map->PlaceIsoTile(0,0,0,-1,&placed,0) && !placed && Fingerprint(*map)==unchanged,
              "an invalid cliff-to-ramp stamp cannot raise low ground or change any terrain cell");
        Check(map->CliffFootprintFits(map->GetCellAt(x+3,y+1),8,0),"the approved C8 connection to R2 still fits at its real upper terminal");
        Check(!map->CliffFootprintFits(map->GetCellAt(x+3,y+1),8,4),"a matching ramp direction still requires the same cliff datum");
    }

    void ShoreStampIsAtomic()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map,42);
        LoadTheaterFixture(*map,0);
        const int x = map->size_.mapWidth, y = map->size_.mapHeight;
        const int tile = map->shorePieces_ + 5;
        const int waterOwner = 7;
        const auto& shape = *map->FootprintForTile(tile);
        Check(shape.w == 2 && shape.h == 3,"use the same six-frame corner as the original failed stamp");
        if (shape.w != 2 || shape.h != 3) return;
        for (int dy = 0; dy < shape.h; ++dy) for (int dx = 0; dx < shape.w; ++dx) {
            auto* cell = map->GetCellAt(x+dx,y+dy);
            cell->IsoTileTypeIndex = 0;
            cell->Height = cell->Level = cell->SlopeIndex = 0;
            map->WorkAt(x+dx,y+dy).data[14] = 0;
        }
        auto* blocked = map->GetCellAt(x+1,y+2);
        blocked->IsoTileTypeIndex = map->WaterFillTile();
        map->WorkAt(x+1,y+2).data[14] = waterOwner + 1;
        map->currentBuildingType_ = tile;
        map->SetFoundationCenter({static_cast<int16_t>(x),static_cast<int16_t>(y)});
        const auto before = Fingerprint(*map);
        bool placed = true;
        Check(!map->PlaceIsoTile(map->shorePieces_,map->shorePieces_+41,0,waterOwner,&placed,0) && !placed,
            "the last conflicting water frame rejects the corner");
        Check(Fingerprint(*map)==before,"a rejected shore corner cannot leave its earlier frames behind");
        Check(map->WorkAt(x,y).data[14]==0 && map->WorkAt(x+1,y+2).data[14]==waterOwner+1,
            "a rejected corner cannot transfer ownership of the earlier cells");

        blocked->IsoTileTypeIndex = 0;
        Check(map->PlaceIsoTile(map->shorePieces_,map->shorePieces_+41,0,waterOwner,&placed,0) && placed,
            "the same corner fits once its final cell is available");
        for (int dy = 0; dy < shape.h; ++dy) for (int dx = 0; dx < shape.w; ++dx) {
            const auto* cell = map->GetCellAt(x+dx,y+dy);
            Check(cell->IsoTileTypeIndex==tile && cell->Height==dx+dy*shape.w
                && map->WorkAt(x+dx,y+dy).data[14]==waterOwner,
                "every native shore frame and its owner are published together");
        }
    }

    void DryRampTerminalFoundation()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map,42);
        LoadTheaterFixture(*map,0);
        const int ox = map->size_.mapWidth-268, oy = map->size_.mapHeight-267;
        // Captured just after ReseedRegions and before wall painting in the
        // first layout of 0021. Later height and seam passes left this R7
        // terminal unmatched, then rebuilt the whole wall field to undo it.
        std::ifstream fixture("MapGenerator/Tests/Fixtures/CliffRampReference/3265758597-buried-terminal.state");
        std::string header;
        std::getline(fixture,header);
        int x, y, tile, sub, level, ramp, locked, decor, overlay, overlayData;
        int cells = 0;
        while (fixture >> x >> y >> tile >> sub >> level >> ramp >> locked >> decor >> overlay >> overlayData) {
            auto* cell = map->GetCellAt(x+ox,y+oy);
            cell->IsoTileTypeIndex=tile;
            cell->Height=static_cast<uint8_t>(sub);
            cell->Level=static_cast<uint8_t>(level);
            cell->SlopeIndex=static_cast<uint8_t>(ramp);
            cell->OverlayTypeIndex=overlay;
            ++cells;
        }
        Check(cells==49,"saved provisional ramp terminal window is available");
        if (cells!=49) return;
        const auto catalogue=map->CaptureTerrainCatalogue();
        const std::vector<Placement> flank{{267+ox,267+oy,map->slopeSetPiecesIndex_+6,4,true}};
        const auto before=Fingerprint(*map);
        Check(!map->DryRampTerminalsFit(catalogue,flank),"R7 buried in the high plane has no native cliff foundation");
        Check(Fingerprint(*map)==before,"terminal rejection leaves both banks untouched");

        map->GetCellAt(269+ox,267+oy)->Level=4;
        Check(!map->DryRampTerminalsFit(catalogue,flank),"a footing with no continuation cannot close the native joint");
        // Supply the landing for the free end of the first wall as well.
        // This fixture stops after the short joint; ordinary wall placement
        // can continue along these two cells at the same datum.
        map->GetCellAt(270+ox,267+oy)->Level=4;
        map->GetCellAt(271+ox,267+oy)->Level=4;
        std::vector<Placement> mates;
        Check(map->DryRampTerminalsFit(catalogue,flank,nullptr,&mates) && mates.size()==1,
            "a lower footing beside the same R7 identifies its native return");
        if (mates.size()!=1) return;
        const XY paved{268+ox,269+oy};
        auto* tread = map->GetCellAt(paved.first,paved.second);
        RandomMapGenerator::RampTransaction transaction{267+ox,267+oy,8,{}};
        transaction.before.push_back({*tread,map->WorkAt(paved.first,paved.second)});
        transaction.wallApproaches = mates;
        map->rampTransactions_.push_back(std::move(transaction));
        tread->IsoTileTypeIndex = map->pavedRoadSlopesIndex_;
        tread->SlopeIndex = 1;
        const auto unpavedPlan = Fingerprint(*map);
        map->StampHighwayCliffMates(nullptr,mates.front().datum);
        Check(Fingerprint(*map)==unpavedPlan,"ordinary stamping ignores a mate from an unused grade plan");
        map->frozenHighwayPaving_.push_back(paved);
        map->CaptureCliffGround();
        const char* evidence = std::getenv("RMG_TEST_PAVED_RAMP_MATES");
        if (evidence) WriteConnectionState(*map,std::filesystem::path(evidence)/"mate-before.state");
        map->StampHighwayCliffMates(nullptr,mates.front().datum);
        if (evidence) WriteConnectionState(*map,std::filesystem::path(evidence)/"mate-after.state");
        const auto& mate = mates.front();
        const auto& shape = catalogue.shapes.at(mate.tile);
        Check(std::all_of(shape.frames.begin(),shape.frames.end(),[&](const auto& frame) {
            const auto* cell = map->GetCellAt(mate.x+frame.x,mate.y+frame.y);
            return cell->IsoTileTypeIndex==mate.tile && cell->Height==frame.sub && cell->Level==mate.datum+frame.z;
        }),"ordinary stamping installs every approved native frame beside a paved ramp");
        Check(tread->IsoTileTypeIndex==map->pavedRoadSlopesIndex_ && tread->SlopeIndex==1,
            "installing the mate leaves committed pavement alone");
    }

    void PavedRampContourHandoff()
    {
        using namespace MapGenConnections;
        struct Trial { const char* fixture; int entryLevel, originY, flankOffset; bool assembleReturn; };
        constexpr Trial trials[] = {
            {"3154650308-prefab-handoff.state",0,169,0,false},
            {"3154650308-prefab-handoff.state",4,169,0,false},
            {"3154650308-stacked-handoff.state",-1,140,4,false},
            {"3154650308-prefab-handoff.state",0,169,0,true},
        };
        for (const auto& trial : trials) {
            const bool stacked = trial.flankOffset != 0;
            const auto directory = std::filesystem::path("MapGenerator/Tests/Fixtures/CliffRampReference");
            std::ifstream source(directory/trial.fixture);
            int width, height, base;
            if (!(source >> width >> height >> base)) {
                Check(false,"the fixed paved ramp heightfield is available");
                return;
            }
            TerrainCells::Entries original;
            int x, y, tile, sub, level, ramp, locked, decor, overlay, overlayData;
            while (source >> x >> y >> tile >> sub >> level >> ramp >> locked >> decor >> overlay >> overlayData)
                original.push_back({{x,y},{tile,sub,level,ramp,locked!=0,false,false,overlay,overlayData}});
            Check(original.size()==899,"the saved window contains the full neighbourhood of the fixed port");
            if (original.size()!=899) return;
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(123,0);
            cfg.overrideMapWidth = width;
            cfg.overrideMapHeight = height;
            LoadTheaterFixture(*map,0);
            if (!map->GenerateMapBody(cfg)) {
                Check(false,"the paved ramp replay initializes");
                return;
            }
            LoadRampAttrs(*map);
            map->baseLevel_ = base;
            if (!map->workCells_) map->workCells_ = new WorkCell[map->size_.workSide*map->size_.workSide];
            const auto catalogue = map->CaptureTerrainCatalogue();
            const int flankTile = map->slopeSetPiecesIndex_+trial.flankOffset;
            RandomMapGenerator::RampTransaction grade{193,trial.originY,stacked ? 8 : 4,{}};
            for (const auto& [at,frame] : original) {
                auto* cell = map->GetCellAt(at.first,at.second);
                cell->IsoTileTypeIndex = frame.tile;
                cell->Height = static_cast<uint8_t>(frame.sub);
                cell->Level = static_cast<uint8_t>(frame.level);
                cell->SlopeIndex = static_cast<uint8_t>(frame.ramp);
                cell->OverlayTypeIndex = frame.overlay;
                cell->OverlayData = static_cast<uint8_t>(frame.overlayData);
                map->WorkAt(at.first,at.second).Byte(74) = 1;
                const bool paved = catalogue.roadShapes.count(frame.tile) != 0;
                if (paved) map->frozenHighwayPaving_.push_back(at);
                if (std::abs(at.second-trial.originY) <= 6 && ((paved && frame.ramp) || frame.tile==flankTile))
                    grade.before.push_back({*cell,map->WorkAt(at.first,at.second)});
            }
            std::sort(map->frozenHighwayPaving_.begin(),map->frozenHighwayPaving_.end());
            map->rampTransactions_.push_back(std::move(grade));
            // The single-tier trials change only the ground facing the wing.
            // The two-tier trial keeps the original unmodified height field.
            if (trial.entryLevel >= 0) map->GetCellAt(192,170)->Level = static_cast<uint8_t>(trial.entryLevel);
            map->CaptureCliffGround();
            const RandomMapGenerator::RegionalContourPlan regionalPlan;
            map->StampHighwayCliffMates(trial.assembleReturn ? &regionalPlan : nullptr,stacked ? 4 : 0);
            const char* evidence = std::getenv("RMG_TEST_PAVED_RAMP_MATES");
            const std::string label = trial.assembleReturn ? "regional" : stacked ? "stacked" : "single-"+std::to_string(trial.entryLevel);
            if (evidence) WriteConnectionState(*map,std::filesystem::path(evidence)/(label+"-planned.state"));
            const auto at = [&](int x,int y) { return map->GetCellAt(x,y); };
            if (stacked) {
                Check(at(192,142)->Level==8 && at(192,143)->Level==8 && at(191,142)->Level==4,
                    "the lower wall moves outward to make room for two upper seats before ordinary paving");
            } else {
                Check(at(192,170)->IsoTileTypeIndex==map->shoreTileIndex_+33 && at(192,170)->Level==4,
                    "a fixed road wing connects on the high or low side of the raw height edge");
                Check((at(194,175)->IsoTileTypeIndex!=0) == trial.assembleReturn,
                    "the regional handoff installs the first full cliff past the return before ordinary paving");
            }
            const int top = stacked ? 129 : 162, bottom = stacked ? 154 : 185;
            std::vector<MapCell*> window;
            for (int x=185;x<=204;++x) for (int y=top;y<=bottom;++y) window.push_back(at(x,y));
            map->PlaceCliffs(&window,false);
            if (evidence) WriteConnectionState(*map,std::filesystem::path(evidence)/(label+"-paved.state"));
            const auto proof = MapGenConnections::Check(Crop(map->CaptureTerrainConnections(),185,top,204,bottom));
            const auto badPort = std::find_if(proof.issues.begin(),proof.issues.end(),[&](const Issue& issue) {
                if (!issue.hard || issue.code!="cliff_port") return false;
                if (stacked) return issue.x>=191 && issue.x<=195 && issue.y>=139 && issue.y<=147;
                return (issue.x==193 && issue.y==170) || (issue.x==194 && issue.y==174);
            });
            if (badPort!=proof.issues.end()) std::printf("PAVED-RAMP-HANDOFF trial=%s open=%d,%d tile=%d\n",
                label.c_str(),badPort->x,badPort->y,badPort->tile);
            Check(badPort==proof.issues.end(),"the fixed wing and adjoining cliff lines are closed after ordinary paving");
            Check(std::all_of(original.begin(),original.end(),[&](const auto& entry) {
                const auto& [pos,frame] = entry;
                if (!catalogue.roadShapes.count(frame.tile) && frame.tile!=flankTile) return true;
                const auto* cell = at(pos.first,pos.second);
                return cell->IsoTileTypeIndex==frame.tile && cell->Height==frame.sub
                    && cell->Level==frame.level && cell->SlopeIndex==frame.ramp;
            }),"native contour paving preserves the fixed road and wing frames");
        }
    }

    void PavedRampOffsetReturn()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(123,0);
        std::ifstream source("MapGenerator/Tests/Fixtures/CliffRampReference/3154650308-offset-paved-return.state");
        int base;
        if (!(source >> cfg.overrideMapWidth >> cfg.overrideMapHeight >> base)) {
            Check(false,"the frozen road and stacked cliff are readable");
            return;
        }
        LoadTheaterFixture(*map,0);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"the frozen ramp scene initializes");
            return;
        }
        LoadRampAttrs(*map);
        map->baseLevel_ = base;
        if (!map->workCells_) map->workCells_ = new WorkCell[map->GetWorkCellCount()];
        auto catalogue = map->CaptureTerrainCatalogue();
        std::vector<MapCell*> window;
        std::vector<std::pair<XY,Cell>> fixed;
        int decor;
        for (XY at; source >> at.first >> at.second;) {
            Cell c;
            if (!(source >> c.tile >> c.sub >> c.level >> c.ramp >> c.locked >> decor >> c.overlay >> c.overlayData)) {
                Check(false,"each frozen cell has its unmodified height and native frame");
                return;
            }
            auto* cell = map->GetCellAt(at.first,at.second);
            cell->IsoTileTypeIndex = c.tile;
            cell->Height = static_cast<uint8_t>(c.sub);
            cell->Level = static_cast<uint8_t>(c.level);
            cell->SlopeIndex = static_cast<uint8_t>(c.ramp);
            cell->OverlayTypeIndex = c.overlay;
            cell->OverlayData = static_cast<uint8_t>(c.overlayData);
            map->WorkAt(at.first,at.second).Byte(74) = 1;
            window.push_back(cell);
            if (catalogue.roadShapes.count(c.tile)) map->frozenHighwayPaving_.push_back(at);
            if (catalogue.roadShapes.count(c.tile) || c.tile == map->slopeSetPiecesIndex_+3)
                fixed.emplace_back(at,c);
        }
        Check(window.size()==1260,"the frozen window includes both tiers and the fixed road");
        std::sort(map->frozenHighwayPaving_.begin(),map->frozenHighwayPaving_.end());
        map->RegisterFixedTerrain();
        const auto& reservations = *map->frozenTerrainReservations_;
        const XY wing{263,147}, socket{263,146};
        Check(reservations.frames.count(wing) && reservations.sockets.count(socket),
            "freezing a road wing reserves its native frames and its separate socket");
        Check(!RespectsTerrainSocket(reservations,catalogue.shapes,socket,{262,145,map->shoreTileIndex_+16,4,true}),
            "an upper-tier foot cannot take the lower-tier wing socket");
        Check(RespectsTerrainSocket(reservations,catalogue.shapes,socket,{263,146,map->shoreTileIndex_+33,0,true}),
            "the compatible lower-tier cliff return is allowed at the socket");
        const auto reservationScene = Crop(map->CaptureTerrainConnections(false),251,134,274,158);
        const auto& openSocket = reservationScene.cells.at(socket);
        Check(openSocket.reservedTerrainPort && !CanGradeTerrain(openSocket,true),
            "the construction draft reserves the socket against ordinary terrain grading");
        {
            // A stale engineering draft may have been captured before the
            // wing was fixed. Publication must check the live registry,
            // whether or not that draft carries its own reservation flags.
            Snapshot stale = reservationScene;
            stale.terrainReservations.reset();
            const XY other{251,135};
            const int otherLevel = stale.cells.at(other).level;
            ++stale.cells.at(other).level;
            auto& fill = stale.cells.at(socket);
            fill.tile = 0;
            fill.sub = fill.ramp = 0;
            ++fill.level;
            Check(map->FixedTerrainConflict(stale) == socket
                && !map->ApplyTerrainConnectionChanges(stale),
                "a deferred ground edit cannot close a fixed ramp socket");
            Check(map->GetCellAt(other.first,other.second)->Level == otherLevel,
                "a rejected construction draft leaves its unrelated cells unchanged");
            stale.cells.at(socket) = openSocket;
            ++stale.cells.at(wing).level;
            Check(map->FixedTerrainConflict(stale) == wing
                && !map->ApplyTerrainConnectionChanges(stale),
                "the same publisher rejects changes to the fixed wing itself");
        }
        const auto tryImage = [&](const Placement& image) {
            auto draft = reservationScene;
            for (const auto& frame : draft.shapes.at(image.tile).frames) {
                auto& cell = draft.cells.at({image.x+frame.x,image.y+frame.y});
                if (!cell.locked || cell.reservedTerrainPort) cell.level = image.datum+frame.z;
            }
            return StageAdditionalImages(draft,{image}) && !map->FixedTerrainConflict(draft);
        };
        Check(!tryImage({262,145,map->shoreTileIndex_+16,4,true}),
            "the native terrain writer also rejects the upper-tier foot");
        Check(tryImage({263,146,map->shoreTileIndex_+33,0,true}),
            "the native terrain writer can fill the marked socket with the matching cliff");
        for (auto* c : window) map->CliffPass(c,-1);
        map->RepairCliffHeightfield(&window);
        map->CaptureCliffGround();
        RandomMapGenerator::RegionalContourPlan contours;
        contours.pavedRampWings.push_back({262,147,map->slopeSetPiecesIndex_+3,0,true});
        map->StampHighwayCliffMates(&contours,contours.pavedRampWings.front().datum);
        const auto surface = [&] {
            return Crop(map->CaptureTerrainConnections(false),251,134,274,158);
        };
        const auto hasOpenWing = [&](const Snapshot& scene) {
            return UnmatchedCliffPorts(scene).count({263,147,0}) != 0;
        };
        Check(!hasOpenWing(surface()),"the fixed lower wing reserves a native return before the upper cliff can use its cells");
        const XY alternateSeat{265,146};
        Check(map->frozenTerrainReservations_->rampApproach.count(alternateSeat) != 0,
            "a lower ramp has a spare seat while the return is being built");
        map->RefreshRampApproachReservations(catalogue);
        Check(!map->frozenTerrainReservations_->rampApproach.count(alternateSeat)
            && map->frozenTerrainReservations_->sockets.count(socket)
            && map->frozenTerrainReservations_->FixedFrame(wing),
            "a matched return releases spare seats while the exact socket and wing stay fixed");
        map->PlaceCliffs(&window,false);
        const auto paved = surface();
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        wchar_t capturePath[32768];
        if (GetEnvironmentVariableW(L"RMG_CAPTURE_FIXED_RESERVATIONS",capturePath,32768)) {
            map->outputDir_ = std::filesystem::path(capturePath).wstring()+L"/";
            map->SaveContourStage(L"before-fixed-cliff-return-",&reservationScene);
            map->SaveContourStage(L"after-fixed-cliff-return-",&paved);
        }
#endif
        Check(!hasOpenWing(paved),"ordinary cliff paving preserves the lower wing's connection");
        const auto audit = MapGenConnections::Check(paved);
        Check(std::none_of(audit.issues.begin(),audit.issues.end(),[](const Issue& issue) {
            return issue.hard && (issue.code == "unpainted_height_edge" || issue.code == "cliff_port")
                && issue.x >= 263 && issue.x <= 267 && issue.y >= 144 && issue.y <= 148;
        }),"no exposed height edge or cliff port remains around the return");
        Check(std::all_of(fixed.begin(),fixed.end(),[&](const auto& entry) {
            const auto& [at,c] = entry;
            const auto* cell = map->GetCellAt(at.first,at.second);
            return cell->IsoTileTypeIndex == c.tile && cell->Height == c.sub && cell->Level == c.level
                && cell->SlopeIndex == c.ramp;
        }),"cliff construction preserves the original road and wing frames");
    }

    void RaisedWalkingRampSocket()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(123,0);
        std::ifstream source("MapGenerator/Tests/Fixtures/CliffRampReference/3154650308-raised-walking-socket.state");
        int base;
        if (!(source >> cfg.overrideMapWidth >> cfg.overrideMapHeight >> base)) {
            Check(false,"the frozen upper walking slope is readable");
            return;
        }
        LoadTheaterFixture(*map,0);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"the frozen walking slope initializes");
            return;
        }
        LoadRampAttrs(*map);
        map->baseLevel_ = base;
        if (!map->workCells_) map->workCells_ = new WorkCell[map->GetWorkCellCount()];
        const int rampTile = map->slopeSetPiecesIndex_+6;
        RandomMapGenerator::RampTransaction ramp{233,105,8,{}};
        std::vector<MapCell*> window;
        for (XY at; source >> at.first >> at.second;) {
            Cell frame;
            int decor;
            if (!(source >> frame.tile >> frame.sub >> frame.level >> frame.ramp >> frame.locked >> decor >> frame.overlay >> frame.overlayData)) {
                Check(false,"the walking slope fixture contains complete frames");
                return;
            }
            auto* cell = map->GetCellAt(at.first,at.second);
            cell->IsoTileTypeIndex = frame.tile;
            cell->Height = static_cast<uint8_t>(frame.sub);
            cell->Level = static_cast<uint8_t>(frame.level);
            cell->SlopeIndex = static_cast<uint8_t>(frame.ramp);
            cell->OverlayTypeIndex = frame.overlay;
            cell->OverlayData = static_cast<uint8_t>(frame.overlayData);
            auto& work = map->WorkAt(at.first,at.second);
            work.Byte(74) = 1;
            window.push_back(cell);
            if (frame.tile == rampTile && frame.level >= ramp.level-4) ramp.before.push_back({*cell,work});
        }
        Check(window.size()==961 && ramp.before.size()==3,"the real high-side wing and the unpaved contour are present");
        // Publish this real walking ramp by the same sparse path used
        // during selection, with no final terrain inventory to find it.
        const auto empty = std::make_shared<TerrainReservations>();
        map->frozenTerrainReservations_ = empty;
        map->RegisterFixedRamp(ramp);
        map->rampTransactions_.push_back(ramp);
        RandomMapGenerator::RegionalContourPlan contours;
        const auto scene = [&] { return Crop(map->CaptureTerrainConnections(false),226,97,245,114); };
        const auto before = scene();
        const XY mouth{235,105};
        const auto* ground = map->GetCellAt(mouth.first,mouth.second);
        Check(!empty->Contains(mouth) && before.cells.at(mouth).reservedTerrainPort,
            "the next planner sees the accepted ramp's socket and earlier snapshots stay immutable");
        Check(ground && !map->FitsFixedTerrain(*ground,mouth.first,mouth.second,0,4,
            {mouth.first,mouth.second,0,4,true}),
            "later grade work cannot lower the bare socket or replace it with ordinary tread");
        Check(std::all_of(ramp.before.begin(),ramp.before.end(),[&](const auto& old) {
            const auto at = static_cast<uint32_t>(old.cell.MapCoords);
            return map->IsFixedTerrainCell(at&0xffff,at>>16);
        }),"the accepted ramp's occupied frames are available before ordinary cliff construction");
        Check(UnmatchedCliffPorts(before).count({234,105,4}) && before.cells.at({235,105}).level == 8,
            "ordinary cliff construction starts with the fixed walking wing's vacant high-side socket");
        map->PlaceCliffs(&window,false,&contours);
        const auto after = scene();
        Check(!UnmatchedCliffPorts(after).count({234,105,4}),"ordinary cliff construction closes the elevated walking socket");
        const auto audit = MapGenConnections::Check(after);
        const auto localConflict = [](const Issue& issue) {
            return issue.hard && issue.x >= 234 && issue.x <= 236 && issue.y >= 103 && issue.y <= 106;
        };
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        for (const auto& issue : audit.issues) if (localConflict(issue))
            std::printf("WALKING-SOCKET-ISSUE %s at=%d,%d tile=%d neighbor=%d\n",
                issue.code.c_str(),issue.x,issue.y,issue.tile,issue.otherTile);
        wchar_t capturePath[32768];
        if (GetEnvironmentVariableW(L"RMG_CAPTURE_FIXED_RESERVATIONS",capturePath,32768)) {
            map->outputDir_ = std::filesystem::path(capturePath).wstring()+L"/";
            map->SaveContourStage(L"before-raised-walking-socket-",&before);
            map->SaveContourStage(L"after-raised-walking-socket-",&after);
        }
#endif
        Check(std::none_of(audit.issues.begin(),audit.issues.end(),localConflict),
            "the original exposed height edge and the two open ports are gone");
        Check(std::all_of(ramp.before.begin(),ramp.before.end(),[&](const auto& old) {
            const auto coords = static_cast<uint32_t>(old.cell.MapCoords);
            const auto* cell = map->GetCellAt(coords&0xffff,coords>>16);
            return cell->IsoTileTypeIndex == old.cell.IsoTileTypeIndex && cell->Height == old.cell.Height
                && cell->Level == old.cell.Level && cell->SlopeIndex == old.cell.SlopeIndex;
        }),"closing the gap keeps the original walking wing intact");
    }

    void NativeRampApproachFootprint()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(123,0);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 100;
        LoadTheaterFixture(*map,0);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"the native ramp approach field initializes");
            return;
        }
        const auto catalogue = map->CaptureTerrainCatalogue();
        const Placement wing{100,100,map->slopeSetPiecesIndex_+4,0,true};
        const auto& art = catalogue.shapes.at(wing.tile);
        for (int x = 95; x <= 105; ++x) for (int y = 95; y <= 105; ++y) {
            auto* cell = map->GetCellAt(x,y);
            cell->IsoTileTypeIndex = cell->Height = cell->Level = cell->SlopeIndex = 0;
            cell->OverlayTypeIndex = -1;
        }
        for (const auto& frame : art.frames) {
            auto* cell = map->GetCellAt(wing.x+frame.x,wing.y+frame.y);
            cell->IsoTileTypeIndex = wing.tile;
            cell->Height = static_cast<uint8_t>(frame.sub);
            cell->Level = static_cast<uint8_t>(frame.z);
            cell->SlopeIndex = static_cast<uint8_t>(frame.ramp);
        }
        TerrainReservations reservations;
        ReserveTerrainImage(reservations,art,wing);
        map->ReserveRampApproach(reservations,catalogue,wing);
        const XY extra{98,100};
        const std::set<XY> expected{{97,101},{97,102},{97,103},
            {98,100},{98,101},{98,102},{98,103},{98,104},
            {99,100},{99,101},{99,102},{99,103},{99,104}};
        Check(reservations.rampApproach.size() == expected.size() && std::all_of(expected.begin(),expected.end(),
            [&](XY at) { return reservations.rampApproach.count(at) == 1; }),
            "the approach reserves the example's five-five-three cells outside the wing's interface");
        const Placement wideMate{98,100,map->shoreTileIndex_+22,0,true};
        const Placement upperWall{98,100,map->shoreTileIndex_+22,4,true};
        Check(!reservations.sockets.count(extra) && reservations.rampApproach.count(extra),
            "a multi-frame RAMP05 return reserves a seat beyond the port diamond");
        Check(RespectsTerrainSocket(reservations,catalogue.shapes,extra,wideMate)
            && !RespectsTerrainSocket(reservations,catalogue.shapes,extra,upperWall),
            "the full seat admits the return and rejects a wall from the upper tier");

        auto* blocked = map->GetCellAt(extra.first,extra.second);
        blocked->IsoTileTypeIndex = map->pavedRoadsIndex_;
        map->frozenHighwayPaving_ = {extra};
        TerrainReservations besideRoad;
        ReserveTerrainImage(besideRoad,art,wing);
        map->ReserveRampApproach(besideRoad,catalogue,wing);
        Check(besideRoad.rampApproach == reservations.rampApproach,
            "existing paving cannot shrink the required approach");

        map->frozenTerrainReservations_ = std::make_shared<TerrainReservations>(std::move(reservations));
        blocked->IsoTileTypeIndex = map->clearTileIndex_;
        Check(!map->FitsFixedTerrainFrame(extra,Cell{map->pavedRoadsIndex_,0,0},catalogue.shapes),
            "a highway planned later cannot claim a secondary subtile of the accepted terminal area");

        const XY innerCrest{98,101}, outerCrest{97,100};
        auto* inner = map->GetCellAt(innerCrest.first,innerCrest.second);
        auto* outer = map->GetCellAt(outerCrest.first,outerCrest.second);
        inner->Level = outer->Level = blocked->Level = 8;
        std::vector<MapCell*> window;
        for (int x = 95; x <= 105; ++x) for (int y = 95; y <= 105; ++y)
            window.push_back(map->GetCellAt(x,y));
        map->RepairCliffHeightfield(&window);
        Check(inner->Level == 4 && outer->Level == 4,
            "the upper crest retreats across an unused lower ramp seat together with the surrounding ground");
        Check(blocked->Level == 8 && map->frozenTerrainReservations_->rampApproach.count(innerCrest),
            "grade correction preserves fixed road height and keeps the lower return's seat reserved for its art");
    }

    void HighwayCliffFootHandoff()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        LoadTheaterFixture(*map,0);
        for (const bool alongX : {true,false}) {
            map->frozenHighwayPaving_.clear();
            map->protectedLandRouteCells_.clear();
            RandomMapGenerator::RegionalContourPlan plan;
            const auto at = [&](int station,int lane) -> XY {
                return alongX ? XY{station,lane} : XY{lane,station};
            };
            ForCells(*map,[&](MapCell* cell,int x,int y) {
                const bool high=(alongX ? y : x)<80;
                cell->Level=high ? 4 : 0;
                cell->IsoTileTypeIndex=cell->Height=cell->SlopeIndex=0;
                cell->OverlayTypeIndex=-1;
                map->WorkAt(x,y).data[14]=high ? 2 : 1;
            });
            for (int station=74; station<=86; ++station) for (int lane=80; lane<=82; ++lane) {
                const auto xy=at(station,lane);
                plan.frames.emplace_back(xy,Cell{map->pavedRoadsIndex_+!alongX,lane-80,0,0});
                map->frozenHighwayPaving_.push_back(xy);
            }
            std::sort(map->frozenHighwayPaving_.begin(),map->frozenHighwayPaving_.end());
            const auto alreadyLow=at(81,79);
            map->GetCellAt(alreadyLow.first,alreadyLow.second)->Level=0;
            map->protectedLandRouteCells_.insert(at(75,79));
            map->protectedLandRouteCells_.insert(at(76,78));
            map->ReserveHighwayCliffFeet(plan);
            const auto cellAt = [&](int station,int lane) {
                const auto xy=at(station,lane);
                return map->GetCellAt(xy.first,xy.second);
            };
            Check(cellAt(80,79)->Level==0 && cellAt(80,78)->Level==0 && cellAt(80,77)->Level==4
                && cellAt(81,78)->Level==0,
                "the full cliff needs two low cells even where one row already separates the road from the crest");
            Check(cellAt(76,79)->Level==4 && cellAt(76,78)->Level==4,
                "a blocked second frame keeps the full profile intact");
            Check(cellAt(75,79)->Level==4 && cellAt(80,80)->Level==0,
                "the shoulder reservation leaves protected terrain and frozen pavement intact");
            Check(map->highwayTerrainReservation_.count(at(80,79))==0,
                "the new cliff foot remains available to the ordinary tile solver");
        }
    }

    void HighwayBridgeViewHandoff()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        LoadTheaterFixture(*map,0);
        map->config_.highwayDensity=100;
        const XY lowDeck{80,80}, highDeck{90,90};
        auto* low=map->GetCellAt(lowDeck.first,lowDeck.second);
        low->OverlayTypeIndex=208; // Paved low bridge center at ground level.
        low->Level=0;
        auto* high=map->GetCellAt(highDeck.first,highDeck.second);
        high->OverlayTypeIndex=MapGenBridgeTiles::PavedHighX;
        high->Level=0;

        auto* cliff=map->GetCellAt(81,82);
        constexpr int slot=25; // This wall's raised second subcell is at (82,82).
        Check(map->CliffFootprintFits(cliff,slot,0),"the ordinary dry wall fits the unreserved ground");
        RandomMapGenerator::RegionalContourPlan plan;
        plan.frames.emplace_back(lowDeck,Cell{0,0,4});
        plan.frames.emplace_back(lowDeck,Cell{0,0,0});
        map->FreezeRegionalHighwayPlan(plan);
        map->activeBridgeViewHeightLimits_=&plan.bridgeViewHeightLimits;
        Check(map->RegionViewHeightLimit(82,82)==3 && map->RegionViewHeightLimit(81,81)==1,
            "the latest approved paved low bridge frame supplies the diagonal height ceilings");
        Check(map->RegionViewHeightLimit(91,92)==5 && map->RegionViewHeightLimit(81,82)==RandomMapGenerator::kMaxTerrainLevel,
            "the elevated bridge reserves each deck lane and leaves non-diagonal terrain free");
        Check(!map->CliffFootprintFits(cliff,slot,0),"ordinary cliff child frames cannot hide a frozen bridge deck");

        low->OverlayTypeIndex=high->OverlayTypeIndex=-1;
        plan.frames.clear();
        map->FreezeRegionalHighwayPlan(plan);
        Check(map->RegionViewHeightLimit(82,82)==RandomMapGenerator::kMaxTerrainLevel,
            "a new plan discards the previous bridge ceilings when those decks are absent");
        map->activeBridgeViewHeightLimits_=nullptr;
    }

    void NativeCliffRampSpacingAndTreads()
    {
        using namespace MapGenConnections;
        constexpr int spacing = MapGenControls::MinAdjacentCliffRampSpacing;
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map,42);
        LoadTheaterFixture(*map,0);
        auto scene = map->CaptureTerrainCatalogue();
        Audit audit;
        std::map<XY,Cell> cells;
        const auto straight = NativeCliffRamp(map->slopeSetPiecesIndex_,map->rampBaseIndex_,4,3);
        const auto shaped = NativeCliffRamp(map->slopeSetPiecesIndex_,map->rampBaseIndex_,4,3,0,1);
        Check(std::equal(straight.flanks.begin(),straight.flanks.end(),shaped.flanks.begin(),shaped.flanks.end(),
            [](const Placement& a,const Placement& b) { return std::tie(a.x,a.y,a.tile) == std::tie(b.x,b.y,b.tile); }),
            "adjusting middle tread heights preserves both native flank ports");
        Check(std::any_of(shaped.tread.begin(),shaped.tread.end(),[](const Frame& f) { return f.ramp > 4; }),
            "the changed tread uses native two-level slope tiles to join different lane heights");
        const auto stamp = [&](Placement placement) {
            placement.complete = true;
            audit.pieces.push_back(placement);
            for (const auto& f : scene.shapes.at(placement.tile).frames)
                cells[{placement.x+f.x,placement.y+f.y}] = {placement.tile,f.sub,f.z,f.ramp};
        };
        const auto mouth = [&](const CliffRampParts& kit,int shift) {
            for (auto p : kit.flanks) {
                p.x += shift;
                stamp(p);
            }
            for (const auto& f : kit.tread)
                cells[{shift+f.x,f.y}] = {map->rampBaseIndex_+f.ramp-1,0,f.z,f.ramp};
        };
        const auto update = [&] {
            std::sort(audit.pieces.begin(),audit.pieces.end(),[](const Placement& a,const Placement& b) {
                return std::tie(a.x,a.y,a.tile) < std::tie(b.x,b.y,b.tile);
            });
            scene.cells.Assign(TerrainCells::Entries(cells.begin(),cells.end()));
        };
        mouth(shaped,0);
        mouth(straight,11);
        update();
        Check(NativeRampPairs(scene,audit.pieces,0).size() == 2,"the offset tread keeps a continuous native crossing");
        Check(NativeCliffRampsSpaced(scene,audit,0,spacing),"close ramps on disconnected cliffs do not share spacing");
        const auto& first = shaped.flanks.front();
        const auto& last = shaped.flanks.back();
        const auto& left = scene.shapes.at(first.tile).ports.front();
        const auto& right = scene.shapes.at(last.tile).ports.front();
        const auto straightWall = std::find_if(scene.shapes.begin(),scene.shapes.end(),[&](const auto& entry) {
            const auto& shape = entry.second;
            return shape.kind == Kind::Cliff && shape.ports.size() == 2
                && shape.ports[0].x == shape.ports[1].x && shape.ports[0].y == shape.ports[1].y
                && std::any_of(shape.ports.begin(),shape.ports.end(),[&](const Port& p) {
                    return p.dir == left.dir && p.side == left.side && CompatibleCliffPorts(shape,p,scene.shapes.at(first.tile),left);
                });
        });
        Check(straightWall != scene.shapes.end(),"the two native ramp outlets have a one-station cliff connector");
        if (straightWall == scene.shapes.end()) return;
        const auto& continuation = straightWall->second.ports.front();
        for (int x = last.x+right.x+1; x < 11+first.x+left.x; ++x)
            stamp({x-continuation.x,last.y+right.y-continuation.y,straightWall->first,0,true});
        update();
        Check(!NativeCliffRampsSpaced(scene,audit,0,spacing),"nearby separate outlets on one connected cliff fail the spacing floor");
        AuditCliffRampSpacing(scene,audit);
        Check(audit.Count("cliff_ramp_spacing")==1 && audit.HardErrors()==0
            && audit.issues.back().expected==10 && audit.issues.back().length<10,
            "map readback reports the measured gap as style advice without blocking export");

        map->config_.connectivity=100;
        map->rampBoundaryLevels_.assign(map->GetWorkCellCount(),0);
        for (int y = 65; y <= 90; ++y) for (int x = 65; x <= 68; ++x)
            map->rampBoundaryLevels_[x+map->size_.workSide*y]=4;
        map->placedRamps_.push_back({65,75,1,4});
        Check(!map->RampPlacementAllowed(65,80,1,4) && !map->RampPlacementAllowed(65,70,1,4),
            "planned openings on the same rim are compared in both directions");
        Check(!map->RampPlacementAllowed(65,84,1,4) && map->RampPlacementAllowed(65,85,1,4),
            "nine cells of cliff separate the planned openings too little and ten cells suffice");
        Check(map->RampPlacementAllowed(68,75,1,4),
            "the opposite bank of a narrow highland keeps its opening when the rim takes the long way around");
        map->placedRamps_.clear();
        map->rampBoundaryLevels_.clear();

        const int x = map->size_.mapWidth, y = map->size_.mapHeight;
        std::vector<MapCell*> dryTreads;
        for (int dy = -2; dy < 7; ++dy) for (int dx = -2; dx < 7; ++dx) {
            auto* cell = map->GetCellAt(x+dx,y+dy);
            const bool ramp = dy >= 0 && dy < 4;
            cell->IsoTileTypeIndex = ramp ? map->rampBaseIndex_+3 : map->clearTileIndex_;
            cell->Level = ramp ? 3-dy : dy < 0 ? 4 : 0;
            cell->SlopeIndex = ramp ? 4 : 0;
            cell->Height = 0;
            cell->OverlayTypeIndex = -1;
            cell->AltFlags = 0;
            dryTreads.push_back(cell);
        }
        const auto before = Fingerprint(*map);
        int anchor = x;
        while (map->CoordHash(anchor,y,map->config_.mapRngSeed)%3 == 0) ++anchor;
        bool sawVariant = false;
        const bool rejected = map->VaryDryRampTread(dryTreads,4,anchor,y,[&] {
            sawVariant = Fingerprint(*map) != before;
            return false;
        });
        Check(sawVariant && !rejected && Fingerprint(*map) == before,
            "route rejection restores the original dry ramp before the caller checks it");
        const bool fitted = map->VaryDryRampTread(dryTreads,4,anchor,y,[&] { return Fingerprint(*map) != before; });
        Check(fitted && Fingerprint(*map) != before,"a compatible route can retain adjusted dry ramp tread heights");
        bool continuous = true;
        for (int dy = -2; dy < 6; ++dy) for (int dx = -2; dx < 6; ++dx) {
            const auto* cell = map->GetCellAt(x+dx,y+dy);
            for (int dir : {1,2}) {
                const auto* peer = map->GetCellAt(x+dx+(dir == 1),y+dy+(dir == 2));
                continuous &= RampEdgeLevels(cell->Level,cell->SlopeIndex,dir)
                    == RampEdgeLevels(peer->Level,peer->SlopeIndex,dir^2);
            }
        }
        Check(continuous,"all shared vertices fit after dry ramp tread variation");
    }

    void PendingNativeCliffRampSpacing()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map,42);
        LoadTheaterFixture(*map,0);
        auto scene = map->CaptureTerrainCatalogue();
        std::ifstream source("MapGenerator/Tests/Fixtures/CliffRampReference/1982091225-short-pending-cliff-join.state");
        if (!(source >> scene.mapWidth >> scene.mapHeight >> scene.baseLevel)) {
            Check(false,"the frozen lake ramp handoff is readable");
            return;
        }
        TerrainCells::Entries entries;
        for (XY at; source >> at.first >> at.second;) {
            Cell cell;
            if (!(source >> cell.tile >> cell.sub >> cell.level >> cell.ramp)) {
                Check(false,"each frozen cell has a complete native frame");
                return;
            }
            entries.emplace_back(at,cell);
        }
        scene.cells.Assign(std::move(entries));
        const auto images = SurveyCliffContourImages(scene);
        const auto wing = std::find_if(images.pieces.begin(),images.pieces.end(),[](const Placement& p) {
            return p.x == 326 && p.y == 183 && p.tile == 386 && p.complete;
        });
        Check(wing != images.pieces.end(),"the proposed walking ramp has a complete external wing");
        if (wing == images.pieces.end()) return;
        const std::vector<Placement> changed{*wing};
        constexpr int spacing = MapGenControls::MinAdjacentCliffRampSpacing;
        Check(NativeCliffRampsSpaced(scene,images,0,spacing,changed),
            "the two already installed ramps have no ordinary connection yet");
        Check(!PendingDryRampOpeningsSpaced(scene,0,spacing,changed),
            "a legal short native join rejects the ramp before ordinary cliff placement");

        // Two real cliff rims from the rejected 930484465 height layout.
        // The wings sit on opposite sides of a short stagger, and a legal
        // native return cannot be assumed when deciding whether to place them.
        const auto terrace = [](XY origin,const auto& rows) {
            return [=](XY at) {
                const unsigned x = at.first-origin.first, y = at.second-origin.second;
                return y < rows.size() && x < rows[y].size() && rows[y][x] == '4' ? 4 : 0;
            };
        };
        constexpr std::array<std::string_view,6> middle{
            "44444444444","44444444444","44444444444","04444444000","04444000000","04000000000"};
        constexpr std::array<std::string_view,8> upper{
            "00044444444","00044444444","00044444444","00044444444",
            "00000444444","00000004444","00000000444","00000000000"};
        using MapGenContours::RampTerminalsTooCloseOnRim;
        Check(RampTerminalsTooCloseOnRim({292,193},2,{289,196},2,4,spacing,terrace(XY{286,191},middle)),
            "the short middle cusp rejects the second native ramp on the planned rim");
        Check(RampTerminalsTooCloseOnRim({319,149},2,{316,152},2,4,spacing,terrace(XY{313,145},upper)),
            "the upper stagger still uses the same short rim despite a displaced ramp wing");
        // Team continent 223962828. Its earlier highway ramp has a wing
        // six cells west of the original rim. The next walking opening
        // still belongs to that same rim.
        constexpr std::array<std::string_view,12> wideWing{
            "000000000000444","000000000000444","000000000000444","000000000004444",
            "000000000000444","000000000000444","000000000000444","000000000044444",
            "000000000044444","000000000444444","000000000444444","000000044444444"};
        Check(RampTerminalsTooCloseOnRim({187,87},3,{190,90},3,4,spacing,terrace(XY{181,83},wideWing)),
            "a wider highway wing still reserves the nearby walking opening along its own cliff rim");
        const auto separateTerraces = [](XY at) {
            const auto [x,y] = at;
            return x >= 0 && x <= 20 && ((y >= 0 && y <= 2) || (y >= 5 && y <= 7)) ? 4 : 0;
        };
        Check(!RampTerminalsTooCloseOnRim({9,2},2,{9,7},2,4,spacing,separateTerraces),
            "parallel rims on two separate terraces do not block each other");
        Check(!RampTerminalsTooCloseOnRim({5,2},2,{15,2},2,4,spacing,separateTerraces),
            "a free rim span of exactly ten cells is allowed");

        using MapGenContours::CliffRimEdge;
        using MapGenContours::RimEdge;
        using MapGenContours::RampCutsRimArc;
        const auto onRim = [&](RimEdge edge) {
            constexpr XY outside[]{{0,-1},{1,0},{0,1},{-1,0}};
            const auto [x,y] = MapGenContours::RimLandCell(edge.corner,edge.outward);
            const auto [dx,dy] = outside[edge.outward];
            return separateTerraces({x,y}) == 4 && separateTerraces({x+dx,y+dy}) == 0;
        };
        const auto west = CliffRimEdge({5,2},2);
        const auto east = CliffRimEdge({15,2},2);
        Check(RampCutsRimArc(west,east,{9,2},true,14,onRim),
            "a walking ramp can replace the directed rim interval through its surveyed crest");
        Check(!RampCutsRimArc(west,east,{17,2},true,14,onRim),
            "two nearby sockets cannot claim an interval that bypasses the walking ramp crest");
        Check(!RampCutsRimArc(west,CliffRimEdge({9,7},2),{9,2},true,60,onRim),
            "a ramp cut cannot join parallel edges on different original terraces");
    }

    void PendingAttachedCliffRampSpacing()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map,42);
        LoadTheaterFixture(*map,0);
        auto scene = map->CaptureTerrainCatalogue();
        std::ifstream source("MapGenerator/Tests/Fixtures/CliffRampReference/1016397180-pending-attached-wall.state");
        if (!(source >> scene.mapWidth >> scene.mapHeight >> scene.baseLevel)) {
            Check(false,"the frozen archipelago ramp handoff is readable");
            return;
        }
        TerrainCells::Entries entries;
        for (XY at; source >> at.first >> at.second;) {
            Cell cell;
            if (!(source >> cell.tile >> cell.sub >> cell.level >> cell.ramp >> cell.locked)) {
                Check(false,"each frozen cliff frame has its original level and reservation");
                return;
            }
            entries.emplace_back(at,cell);
        }
        scene.cells.Assign(std::move(entries));
        const auto images = SurveyCliffContourImages(scene);
        const auto wing = std::find_if(images.pieces.begin(),images.pieces.end(),[](const Placement& p) {
            return p.x == 163 && p.y == 226 && p.tile == 386 && p.complete;
        });
        Check(wing != images.pieces.end(),"the second walking ramp has a complete native wing");
        if (wing == images.pieces.end()) return;
        const std::vector<Placement> changed{*wing};
        constexpr int spacing = MapGenControls::MinAdjacentCliffRampSpacing;
        Check(NativeCliffRampsSpaced(scene,images,0,spacing,changed),
            "the attached ordinary cliff pieces do not yet form a short join");
        Check(!PendingDryRampOpeningsSpaced(scene,0,spacing,changed),
            "retileable ordinary wall ends expose the short native join before the second ramp is accepted");
        for (int y : {229,230}) scene.cells.at({164,y}).locked = true;
        Check(PendingDryRampOpeningsSpaced(scene,0,spacing,changed),
            "the same short connection is unavailable if both attached ordinary pieces are reserved");
    }

    void CombinedHighwayRampSpacing()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map,42);
        LoadTheaterFixture(*map,0);
        auto combined = map->CaptureTerrainCatalogue();
        std::ifstream fixture("MapGenerator/Tests/Fixtures/2550711517-combined-highway-ramps.state");
        if (!(fixture >> combined.mapWidth >> combined.mapHeight >> combined.baseLevel)) {
            Check(false,"the frozen 0004 highway grades are readable");
            return;
        }
        std::string line;
        TerrainCells::Entries entries;
        while (std::getline(fixture,line)) {
            std::istringstream row(line);
            XY at;
            Cell cell;
            if (row >> at.first >> at.second >> cell.tile >> cell.sub >> cell.level >> cell.ramp)
                entries.emplace_back(at,cell);
        }
        combined.cells.Assign(std::move(entries));
        const auto proof = MapGenConnections::Check(combined);
        const auto oneOpening = [&](int removeY) {
            auto single = combined;
            for (const auto& piece : proof.pieces) {
                const auto& shape = combined.shapes.at(piece.tile);
                if (shape.kind != Kind::Ramp || piece.x < 371 || piece.x > 380 || std::abs(piece.y-removeY)>3) continue;
                for (const auto& frame : shape.frames) {
                    const auto c = single.cells.find({piece.x+frame.x,piece.y+frame.y});
                    if (c != single.cells.end()) c->second = {};
                }
            }
            return single;
        };
        const auto north = oneOpening(202);
        const auto south = oneOpening(194);
        constexpr int Spacing = MapGenControls::MinAdjacentCliffRampSpacing;
        Check(NewNativeCliffRampsSpaced(south,north,MapGenConnections::Check(north),Spacing)
            && NewNativeCliffRampsSpaced(north,south,MapGenConnections::Check(south),Spacing),
            "each highway opening in the frozen pair passes the separate spacing check");
        Check(NewNativeCliffRampsSpaced(north,combined,proof,Spacing)
            && NewNativeCliffRampsSpaced(south,combined,proof,Spacing),
            "the frozen paved cuts remain legal because their connected cliff trace exceeds the minimum spacing");
        Check(NewNativeCliffRampsSpaced(combined,combined,proof,Spacing),
            "the route check leaves a pre-existing unrelated pair alone");
    }

    void WaterShoreDirectionLimit()
    {
        using namespace MapGenConnections;
        Snapshot scene;
        Audit proof;
        const auto piece = [&](int tile, Kind kind, int slot, XY at, std::initializer_list<Port> ports) {
            auto& shape = scene.shapes[tile];
            shape.tile = tile;
            shape.kind = kind;
            shape.slot = slot;
            shape.ports = ports;
            proof.pieces.push_back({at.first,at.second,tile,0,true});
        };
        const auto cellPort = [](int dir) { return Port{0,0,dir,1,0,Domain::Shore}; };
        const auto straight = [&](int tile, XY at, bool alongX, int units) {
            const Port entry = cellPort(alongX ? 3 : 0);
            auto exit = cellPort(alongX ? 1 : 2);
            exit.x = alongX ? units-1 : 0;
            exit.y = alongX ? 0 : units-1;
            piece(tile,Kind::Shore,1,at,{entry,exit});
        };

        // The top track starts at its own fourth cell, so its seven-cell
        // straight section wraps over the emitted chain's start vertex.
        straight(100,{4,0},true,2);
        straight(101,{1,0},true,3);
        straight(108,{6,0},true,2);
        straight(102,{1,2},true,7);
        straight(103,{0,1},false,1);
        straight(103,{8,1},false,1);
        piece(104,Kind::Shore,1,{0,0},{cellPort(2),cellPort(1)});
        piece(105,Kind::Shore,1,{8,0},{cellPort(3),cellPort(2)});
        piece(106,Kind::Shore,1,{8,2},{cellPort(0),cellPort(3)});
        piece(107,Kind::Shore,1,{0,2},{cellPort(1),cellPort(0)});
        auto runs = WaterShoreDirectionRuns(scene,proof);
        Check(std::any_of(runs.begin(),runs.end(),[](const auto& run) {
            return run.start.second == 0 && run.end.second == 0 && run.length == 7 && run.steps.size() == 3
                && std::all_of(run.steps.begin(),run.steps.end(),[](const auto& step) {
                    return step.enterPort >= 0 && step.exitPort >= 0 && step.enterPort != step.exitPort;
                });
        }),"a closed shoreline reports the mixed-size straight run across its starting vertex");

        scene = {};
        proof = {};
        piece(110,Kind::Shore,1,{0,0},{cellPort(3),Port{1,-1,0,1,0,Domain::Shore}});
        piece(111,Kind::Shore,1,{1,-2},{cellPort(2),Port{1,-1,1,1,0,Domain::Shore}});
        piece(110,Kind::Shore,1,{3,-3},{cellPort(3),Port{1,-1,0,1,0,Domain::Shore}});
        runs = WaterShoreDirectionRuns(scene,proof);
        Check(runs.empty(),"a diagonal counts complete grid steps rather than Euclidean distance");
        piece(111,Kind::Shore,1,{4,-5},{cellPort(2),Port{1,-1,1,1,0,Domain::Shore}});
        piece(110,Kind::Shore,1,{6,-6},{cellPort(3),Port{1,-1,0,1,0,Domain::Shore}});
        runs = WaterShoreDirectionRuns(scene,proof);
        Check(runs.size()==1 && runs.front().length==7,
            "seven complete diagonal grid steps exceed the shoreline limit");

        // Same native ports on both theaters, different painted shorelines.
        // The original 42 chord was sqrt(45) completely inside a single TMP.
        // The real shore has a cape. A real continuation past the cape still
        // counts above six and only the neighboring ordinary bank is editable.
        for (bool snow : {false,true}) for (int slot : {41,42}) {
            scene = {};
            proof = {};
            const bool wide=slot==42;
            piece(190,Kind::Shore,slot,{0,0},
                {Port{wide?1:0,wide?4:3,2,1,0,Domain::Shore},Port{wide?7:4,wide?2:1,0,1,0,Domain::Shore}});
            auto& picture=scene.shapes[190];
            picture.width=wide?9:6;
            picture.height=wide?5:4;
            picture.snowShoreArt=snow;
            Check(WaterShoreDirectionRuns(scene,proof,false).empty(),
                "a real SHORE41/42 follows the internal beach in each theater");
            if (!snow && !wide) {
                straight(192,{4,-5},false,6);
                Check(WaterShoreDirectionRuns(scene,proof,false).empty(),
                    "six complete shoreline cells plus a landmark half-cell remain legal");
                straight(193,{4,-6},false,1);
                runs=WaterShoreDirectionRuns(scene,proof,false);
                Check(runs.size()==1 && runs[0].length==7,
                    "a seventh complete shoreline cell exceeds the limit beside a landmark half-cell");
                proof.pieces.pop_back();
                proof.pieces.pop_back();
            }
            std::ostringstream exported;
            WriteCorpusContours(exported,scene,proof,snow);
            const size_t last=wide ? (snow?3:7) : (snow?8:3);
            Check(exported.str().find("\"first\":0,\"last\":"+std::to_string(last)+",")!=std::string::npos,
                "the offline export keeps both dry ports and the interior vertices on one landmark owner");
            if (!snow && wide) {
                straight(191,{7,-4},false,6);
                runs=WaterShoreDirectionRuns(scene,proof,false);
                Check(runs.size()==1 && runs[0].length==7 && runs[0].steps.size()==2
                    && runs[0].steps[0].replaceable!=runs[0].steps[1].replaceable,
                    "a six-cell bank plus a collinear one-cell landmark end is a seven-cell error");
            }
        }

        scene = {};
        proof = {};
        straight(120,{0,0},true,2);
        straight(120,{4,0},true,2);
        piece(121,Kind::WaterBridge,1,{2,0},{cellPort(3),Port{1,0,1,1,0,Domain::Shore},
            Port{0,3,3,2,0,Domain::Shore},Port{1,3,1,2,0,Domain::Shore}});
        Check(WaterShoreDirectionRuns(scene,proof).empty(),"six shoreline cells across a shallow bridge are legal");
        straight(122,{6,0},true,1);
        runs = WaterShoreDirectionRuns(scene,proof);
        Check(runs.size() == 1 && runs.front().length == 7 && runs.front().steps.size() == 4,
            "the native shallow bridge continues the underlying bank without merging the opposite bank");

        scene = {};
        proof = {};
        straight(123,{0,0},true,3);
        piece(124,Kind::WaterCliff,23,{3,0},{cellPort(3),Port{1,0,1,1,0,Domain::Cliff},
            Port{0,0,0,2,0,Domain::Cliff}});
        piece(125,Kind::WaterCliff,5,{5,0},{Port{0,0,3,1,0,Domain::Cliff},
            Port{1,0,1,1,0,Domain::Cliff}});
        Check(WaterShoreDirectionRuns(scene,proof,false).empty(),
            "a three-cell shore next to four cells of wet cliff is within the ordinary shore limit");
        straight(126,{-4,0},true,4);
        runs = WaterShoreDirectionRuns(scene,proof,false);
        Check(runs.size() == 1 && runs.front().length == 7 && runs.front().kind == NativeDirectionKind::NativeShore
            && runs.front().steps.size() == 2 && runs.front().steps[0].replaceable && runs.front().steps[1].replaceable,
            "the seven ordinary shore cells are still rejected without counting the wet cliff frames");

        scene = {};
        proof = {};
        for (int x = 0; x < 10; x += 2)
            piece(125,Kind::WaterCliff,5,{x,0},{Port{0,0,3,1,0,Domain::Cliff},Port{1,0,1,1,0,Domain::Cliff}});
        Check(WaterShoreDirectionRuns(scene,proof,false).empty(),
            "five native water-cliff images do not become ten shoreline cells in the water projection");

        scene = {};
        proof = {};
        scene.shapes[130] = {130,1,-1,1,1,Kind::Water,{{0,0,0,0,0,9}},{}};
        scene.shapes[131] = {131,7,-1,1,1,Kind::Water,{{0,0,0,0,0,9}},{}};
        for (int x = 0; x < 7; ++x) {
            scene.cells[{x,0}] = {};
            scene.cells[{x,1}] = {130};
        }
        AuditWaterShoreDirection(scene,proof);
        Check(proof.Count("shore_direction_length") == 1 && proof.HardErrors() == 1
            && proof.issues.front().length == 7,"seven exposed water-land edges are a hard error without shore art");
        scene.cells.at({3,1}).tile = 131;
        Check(WaterShoreDirectionRuns(scene,proof).empty(),"waterfall detail does not create an exposed water-land edge");

        std::ifstream fixture("MapGenerator/Tests/Fixtures/0031-inland-native-shore-direction.state");
        int width, height, datum;
        if (!(fixture >> width >> height >> datum)) {
            Check(false,"the packed 0031 shoreline fixture is readable");
            return;
        }
        auto map = std::make_unique<RandomMapGenerator>();
        auto config = Config(42);
        config.overrideMapWidth = width;
        config.overrideMapHeight = height;
        Check(map->GenerateMapBody(config),"the packed 0031 cutout uses its real map dimensions");
        LoadTheaterFixture(*map,0);
        auto frozen = map->CaptureTerrainConnections();
        frozen.baseLevel = datum;
        for (auto& entry : frozen.cells) entry.second = {0,0,datum};
        std::string line;
        while (std::getline(fixture,line)) {
            std::istringstream row(line);
            XY at;
            Cell cell;
            if (!(row >> at.first >> at.second >> cell.tile >> cell.sub >> cell.level >> cell.ramp)) continue;
            if (cell.ramp < 0) {
                const auto* frame = map->TileCellAttrAt(cell.tile,cell.sub);
                cell.ramp = frame ? frame->rampType : 0;
            }
            frozen.cells[at] = cell;
        }
        auto frozenProof = MapGenConnections::Check(frozen);
        const auto rejected = WaterShoreDirectionRuns(frozen,frozenProof);
        Check(std::none_of(rejected.begin(),rejected.end(),[](const auto& run) {
            return run.kind == NativeDirectionKind::NativeShore
                && ((run.start == XY{56,343} && run.end == XY{67,354})
                    || (run.end == XY{56,343} && run.start == XY{67,354}));
        }),
            "the packed 0031 bank accepts its five complete diagonal grid steps");

        // Actual successive temperate images from the mainland seed 488681004.
        // Its first 9.5-cell arm starts on a wet cliff, switches to ordinary
        // shore and then turns into a 14-cell second arm. Keep the fixed
        // pieces as context for the beach planner, which can replace only
        // the ordinary shore images around the corner.
        Audit mixedBank;
        mixedBank.pieces={{126,192,151,2,true},{128,193,150,2,true},{130,194,171,2,true},
            {131,195,93,2,true},{133,196,128,2,true},{133,198,114,2,true},
            {133,200,116,2,true},{133,201,117,2,true},{134,203,115,2,true},
            {134,205,114,2,true},{134,207,117,2,true},{135,209,113,2,true},
            {135,211,119,2,true},{137,211,128,2,true}};
        const auto mixedSites=MacroContourSites(frozen,mixedBank,Domain::Shore);
        Check(std::any_of(mixedSites.begin(),mixedSites.end(),[&](const auto& site) {
            return std::abs(site.center.first-133)<=2 && std::abs(site.center.second-197)<=2
                && !site.pieces.empty() && std::all_of(site.pieces.begin(),site.pieces.end(),
                    [&](const auto& key){return frozen.shapes.at(key[2]).kind==Kind::Shore;});
        }),"a sharp bend across wet cliff and beach is offered to the beach planner with its full shoulders");
    }

    void ShoreDirectionClippedEnd()
    {
        using namespace MapGenConnections;
        // The 200x200 inland layout for seed 4194893498 has a clipped
        // SH09 at the end of this otherwise editable eight-cell bank.
        // Retain the actual coordinates and the visible frame of SH09.
        std::ifstream fixture("MapGenerator/Tests/Fixtures/ShoreDirectionRuns/4194893498-border-before.state");
        int width,height,datum;
        if (!(fixture >> width >> height >> datum)) {
            Check(false,"the frozen border bank is readable");
            return;
        }
        auto map=std::make_unique<RandomMapGenerator>();
        auto config=Config(3004353137u,0,100,93);
        config.landType=RmLandType::Inland;
        config.overrideMapWidth=width;
        config.overrideMapHeight=height;
        if (!map->GenerateMapBody(config)) {
            Check(false,"the frozen border bank uses its actual map dimensions");
            return;
        }
        LoadTheaterFixture(*map,0);
        map->LoadGroundTypes();
        map->LoadOverlayTypes();
        map->LoadNeutralTechBuildings();
        map->baseLevel_=datum;
        const size_t workSide=map->size_.workSide;
        map->decorativeTerrain_.assign(workSide*workSide,0);
        ForCells(*map,[&](MapCell* cell,int,int) {
            cell->IsoTileTypeIndex=0;
            cell->Height=0;
            cell->Level=datum;
            cell->SlopeIndex=0;
            cell->OverlayTypeIndex=-1;
            cell->AltFlags=0;
        });
        int x,y,tile,sub,level,ramp,locked,mark,overlay,data;
        while (fixture >> x >> y >> tile >> sub >> level >> ramp >> locked >> mark >> overlay >> data) {
            auto* cell=map->GetCellAt(x,y);
            if (!cell) {
                Check(false,"every frozen frame belongs to the actual playable map");
                return;
            }
            cell->IsoTileTypeIndex=tile;
            cell->Height=static_cast<uint8_t>(sub);
            cell->Level=static_cast<uint8_t>(level);
            cell->SlopeIndex=static_cast<uint8_t>(ramp);
            cell->OverlayTypeIndex=overlay;
            cell->OverlayData=static_cast<uint8_t>(data);
            map->decorativeTerrain_[x+y*workSide]=static_cast<uint8_t>(mark);
            if(locked) map->protectedLandRouteCells_.emplace(x,y);
        }
        const auto before=map->CaptureTerrainConnections();
        const auto original=MapGenConnections::Check(before);
        const auto overlong=WaterShoreDirectionRuns(before,original);
        Check(std::any_of(overlong.begin(),overlong.end(),[](const NativeDirectionRun& run) {
            return run.length==8. && ((run.start==XY{280,135} && run.end==XY{280,119})
                || (run.start==XY{280,119} && run.end==XY{280,135}));
        }),"the partial border picture participates in the original eight-cell bank");
        Check(!map->GetCellAt(140,60) && before.cells.at({141,60}).tile==97,
            "the missing frame is clipped outside the map and its visible neighbour is present");
        map->RefineConnectedTiles(true,false,0,false,false,RandomMapGenerator::ShoreStyleSearch::DirectionLimit);
        const auto after=map->CaptureTerrainConnections();
        const auto proof=MapGenConnections::Check(after);
        const auto runs=WaterShoreDirectionRuns(after,proof);
        Check(std::none_of(runs.begin(),runs.end(),[](const NativeDirectionRun& run) {
            return std::abs(run.at.first-140)<=4 && std::abs(run.at.second-63)<=6;
        }),"the editable shore bends without overwriting the clipped end");
        Check(after.cells.at({141,60}).tile==before.cells.at({141,60}).tile
            && after.cells.at({141,60}).sub==before.cells.at({141,60}).sub,
            "the crop's clipped native frame remains unchanged");
        Check(PreservesHardConstraints(before,after,original,proof),
            "the editable bank preserves all original hard connection constraints");
    }

    void CliffDirectionLimit()
    {
        using namespace MapGenConnections;
        // Small port and tread fixture isolates the length rule from the
        // individual TMP footprints. Each crossing has its own two wings.
        const auto makeRow = [](int firstWidth,int interveningWall,int secondWidth) {
            Snapshot scene;
            Shape west;
            west.tile=100; west.kind=Kind::Ramp; west.width=west.height=1;
            west.frames={{0,0,0,2,2}}; west.ports={{0,0,3}};
            Shape east=west;
            east.tile=101; east.ports={{0,0,1}};
            Shape wall;
            wall.tile=102; wall.kind=Kind::Cliff; wall.width=wall.height=1;
            wall.frames={{0,0,0,0}}; wall.ports={{0,0,3},{0,0,1}};
            scene.shapes[west.tile]=west;
            scene.shapes[east.tile]=east;
            scene.shapes[wall.tile]=wall;
            int x=10;
            const auto addRamp = [&](int width) {
                if (!width) return;
                scene.cells[{x++,10}]={west.tile,0,2,2};
                for(int lane=2; lane<width; ++lane) scene.cells[{x++,10}]={0,0,2,2};
                scene.cells[{x++,10}]={east.tile,0,2,2};
            };
            addRamp(firstWidth);
            for(int i=0; i<interveningWall; ++i) scene.cells[{x++,10}]={wall.tile,0,0,0};
            addRamp(secondWidth);
            return scene;
        };
        const auto directions = [](const Snapshot& scene,RampFlankPairs* pairs=nullptr) {
            return CliffDirectionRuns(scene,SurveyCliffContourImages(scene),pairs);
        };
        RampFlankPairs single,consecutive,separated;
        Check(directions(makeRow(8,2,0),&single).empty() && single.size()==1,
            "a wide individual ramp and its collinear wall do not form a ramp row");
        const auto row=makeRow(4,0,4);
        const auto overlong=directions(row,&consecutive);
        Check(consecutive.size()==2 && overlong.size()==1 && overlong.front().length==8.
            && FirstOverlongNewRamp({},row,overlong) && !FirstOverlongNewRamp(row,row,overlong),
            "two directly connected ramps form one overlong row and can reject a new crossing");
        Check(directions(makeRow(3,0,3)).empty(),"six cells of consecutive ramps are allowed");
        Check(directions(makeRow(4,1,4),&separated).empty() && separated.size()==2,
            "an ordinary wall breaks a row of ramps without changing direction");
        const auto wall=directions(makeRow(4,7,0));
        Check(wall.size()==1 && wall.front().length==7. && wall.front().steps.size()==7,
            "a long ordinary wall still reports its own length beside a ramp");

        // These diagonals reuse the real ports. A large corner (C9/C10)
        // covers three times the span of C12/C34, while each is one piece.
        const auto diagonal = [](std::initializer_list<int> slots) {
            Snapshot scene;
            constexpr XY offsets[]{{0,-1},{1,0},{0,1},{-1,0}};
            XY next{242,88};
            int direction = 3;
            for (int slot : slots) {
                const auto ports = PortsFor(Kind::Cliff,slot);
                const int entrance = ports[0].dir == direction ? 0 : 1;
                const auto& in = ports[entrance];
                const auto& out = ports[entrance^1];
                const XY origin{next.first-in.x,next.second-in.y};
                if (!scene.shapes.count(slot)) {
                    auto& art = scene.shapes[slot];
                    art.tile = art.slot = slot;
                    art.kind = Kind::Cliff;
                    art.width = art.height = 2;
                    art.ports = ports;
                    for (const auto& port : ports) {
                        const int sub = port.x+2*port.y;
                        if (std::none_of(art.frames.begin(),art.frames.end(),[&](const Frame& f) { return f.sub == sub; }))
                            art.frames.push_back({port.x,port.y,sub,0});
                    }
                }
                for (const auto& f : scene.shapes.at(slot).frames)
                    scene.cells[{origin.first+f.x,origin.second+f.y}] = {slot,f.sub,0,0};
                next = {origin.first+out.x+offsets[out.dir].first,origin.second+out.y+offsets[out.dir].second};
                direction = out.dir^2;
            }
            return scene;
        };
        Check(directions(diagonal({9,34,10,34,12})).empty(),
            "a short diagonal is measured in complete grid intervals rather than Euclidean length");
        Check(directions(diagonal({12,34,12,34,12,34})).empty(),
            "six half-cell pictures make three complete diagonal intervals");
        Check(directions(diagonal({12,34,12,34,12,34,12})).empty(),
            "a seventh half-cell picture does not make the cliff longer than six grid cells");
        const auto longDiagonal = directions(diagonal({9,34,10,34,9,34,10,34,12}));
        Check(longDiagonal.size()==1 && longDiagonal.front().length==8.,
            "a long diagonal with multi-cell pictures still exceeds the six-cell limit");

        // A real pre-road archipelago used to report 8 and 9 cells by
        // measuring each individual ramp together with its dry shoulders.
        std::ifstream fixture("MapGenerator/Tests/Fixtures/ContourContext/touching-ramp-shoulders.state");
        int width,height,datum;
        if(!(fixture>>width>>height>>datum)) {Check(false,"native ramp shoulder crop is available");return;}
        auto map=std::make_unique<RandomMapGenerator>();
        auto config=Config(2267796611u,0,4,11);
        config.landType=RmLandType::Archipelago;
        config.playerCount=8;
        config.terrainWavePercent=31;
        config.slopeDensity=95;
        config.overrideMapWidth=width;
        config.overrideMapHeight=height;
        Check(map->GenerateMapBody(config),"native ramp shoulder map initializes");
        LoadTheaterFixture(*map,0);
        LoadRampAttrs(*map);
        map->LoadGroundTypes();
        map->LoadOverlayTypes();
        map->LoadNeutralTechBuildings();
        map->baseLevel_=datum;
        map->decorativeTerrain_.assign(size_t(map->size_.workSide)*map->size_.workSide,0);
        // The solver can consult the live map in addition to the edit snapshot.
        // Restore all ten fields of the stage capture before deriving tile and
        // reservation properties. Keep the original 200x200 coordinate system.
        std::set<XY> included;
        int x,y,tile,sub,level,ramp,locked,mark,overlay,data;
        while(fixture>>x>>y>>tile>>sub>>level>>ramp>>locked>>mark>>overlay>>data) {
            auto* c=map->GetCellAt(x,y);
            if(!c || !included.emplace(x,y).second) {Check(false,"unique playable crop coordinate");return;}
            c->IsoTileTypeIndex=tile;c->Height=static_cast<uint8_t>(sub);c->Level=level;c->SlopeIndex=ramp;
            c->OverlayTypeIndex=overlay;c->OverlayData=static_cast<uint8_t>(data);c->AltFlags=0;
            if(locked && overlay<0 && !map->IsDirtRoadTile(c))
                map->terrainObjects_.emplace_back(CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)},"QA_LOCK");
            map->decorativeTerrain_[x+map->size_.workSide*y]=static_cast<uint8_t>(mark);
        }
        Check(fixture.eof() && included.size()==1804,"the complete 44 by 41 stage crop was restored");
        auto scene=map->CaptureTerrainConnections();
        TerrainCells::Entries local;
        for(const auto& entry:scene.cells) if(included.count(entry.first)) local.push_back(entry);
        scene.cells.Assign(std::move(local));
        auto audit=MapGenConnections::Check(scene);
        RampFlankPairs before,after;
        const auto old=CliffDirectionRuns(scene,audit,&before);
        const RampFlankPairs expectedPairs{{140,233,0,142,237,0},{146,225,0,150,227,0}};
        const auto hasRun=[&](XY start,XY end,double length) {
            return std::any_of(old.begin(),old.end(),[&](const auto& run) {
                return run.datum==0 && run.length==length &&
                    ((run.start==start && run.end==end) || (run.start==end && run.end==start));
            });
        };
        Check(!audit.HardErrors() && before==expectedPairs &&
            !hasRun({284,477},{284,461},8.) && !hasRun({291,454},{309,454},9.),
            "the frozen crop retains both physical ramp pairs without the mixed straight-line reports");
        RampFlankPairs surveyedPairs;
        const auto surveyed = CliffDirectionRuns(scene,SurveyCliffContourImages(scene),&surveyedPairs);
        Check(surveyedPairs == before && std::equal(old.begin(),old.end(),surveyed.begin(),surveyed.end(),
            [](const NativeDirectionRun& a,const NativeDirectionRun& b) {
                return std::tie(a.start,a.end,a.at,a.length,a.datum) == std::tie(b.start,b.end,b.at,b.length,b.datum);
            }),"native contour inventory retains the full audit's ramp pairs and run order");
        map->RefineCliffContours(scene,audit,RandomMapGenerator::CliffContourPass::CliffDirection);
        const auto repairedAudit=MapGenConnections::Check(scene);
        Check(!repairedAudit.HardErrors(),"all native connections remain legal in the repaired crop");
        const auto repaired=CliffDirectionRuns(scene,repairedAudit,&after);
        for(const auto& run:repaired) std::printf("UNRESOLVED CLIFF %d,%d length=%.2f\n",run.at.first,run.at.second,run.length);
        Check(repaired.empty(),"dry native pictures can change both shoulder directions in the frozen crop");
        Check(after==before,"the repair retains the exact original ramp pairs");
    }

    void MixedCliffRunGeometry()
    {
        for(int mode=0;mode<2;++mode) {
            uint64_t reference=0;
            for(int repeat=0;repeat<2;++repeat) {
                auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,869183062u);LoadTheaterFixture(*map,0);
                map->globalOptions_.cliffDensity=100;map->plannedCliffExits_.clear();
                const auto boundary=[&](int x){return mode?65+(x-40)*2/3:85;};
                ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;
                    c->OverlayTypeIndex=-1;c->AltFlags=0;c->Level=x>=40 && x<114 && y>=35 && y<boundary(x)?4:0;});
                const auto rng=map->RNG();map->VaryCliffRuns();int retreat=0,teeth=0,localChanges=0;double excursion=0;
                ForCells(*map,[&](MapCell*c,int x,int y){
                    if(x>=51 && x<=103 && y>=boundary(x)-7 && y<boundary(x) && c->Level==0)++retreat;
                    if(x>=51 && x<=103 && std::abs(y-boundary(x))<=8 && c->Level!=(y<boundary(x)?4:0)) {
                        ++localChanges;excursion=(std::max)(excursion,std::abs(y+.5-boundary(x))/std::sqrt(mode?1.+4./9.:1.));
                    }
                    if(c->Level!=4)return;
                    int n=0;for(const auto d:{std::pair<int,int>{1,0},{0,1},{-1,0},{0,-1}}) {
                        const auto*p=map->GetCellAt(x+d.first,y+d.second);n+=p && p->Level==4;
                    }
                    teeth+=n<2;
                });
                std::printf("run geometry mode=%d retreat=%d changed=%d excursion=%.2f teeth=%d\n",mode,retreat,localChanges,excursion,teeth);
                Check(localChanges>=20 && excursion<=4.,"straight and mixed runs receive compact local deviations within four cells of the original contour");
                Check(teeth==0,"run variation leaves no isolated cells or one-cell teeth");
                R250Random expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"run variation preserves main RNG");
                if(!repeat)reference=Fingerprint(*map);else Check(reference==Fingerprint(*map),"run variation is deterministic");
            }
        }
    }

    void CheckCompleteTerrainImage(RandomMapGenerator& map, int x, int y)
    {
        const auto* c=map.GetCellAt(x,y);
        const auto* a=c?map.TileCellAttrAt(c->IsoTileTypeIndex,0):nullptr;
        Check(a && a->cellsInX>0 && a->cellsInY>0,"terrain image has a real footprint");
        if(!a || a->cellsInX<=0 || a->cellsInY<=0)return;
        const auto* sourceFrame=map.TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
        Check(sourceFrame && sourceFrame->hasFrame,"terrain image source has a real TMP frame");
        if(!sourceFrame || !sourceFrame->hasFrame)return;
        const int datum=c->Level-sourceFrame->heightOffset;
        const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX;
        for(int dy=0;dy<a->cellsInY;++dy)for(int dx=0;dx<a->cellsInX;++dx) {
            const int sub=dx+dy*a->cellsInX;
            if(!map.TileCellHasFrame(c->IsoTileTypeIndex,sub))continue;
            const auto* requiredFrame=map.TileCellAttrAt(c->IsoTileTypeIndex,sub);
            const int requiredLevel=datum+requiredFrame->heightOffset;
            const auto* q=map.GetCellAt(ax+dx,ay+dy);
            // Images at the diamond edge may extend outside the map. Only
            // existing map cells participate in ownership and completeness.
            if(!q)continue;
            if(!(q->IsoTileTypeIndex==c->IsoTileTypeIndex && q->Height==sub && q->Level==requiredLevel)) {
                std::printf("INCOMPLETE-COAST source=(%d,%d)/%d/%d/%d anchor=(%d,%d) required=(%d,%d)/%d actual=%d/%d/%d\n",
                    x,y,c->IsoTileTypeIndex,c->Height,c->Level,ax,ay,ax+dx,ay+dy,sub,
                    q?q->IsoTileTypeIndex:-1,q?q->Height:-1,q?q->Level:-1);
                const auto output=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Release/ReliefRiverQA";
                if(!std::filesystem::exists(output/"Coast-failed.state"))WriteConnectionState(map,output/"Coast-failed.state");
            }
            Check(q->IsoTileTypeIndex==c->IsoTileTypeIndex && q->Height==sub && q->Level==requiredLevel,
                  "shore and water artwork retains every original subframe");
        }
    }

    void CheckMicroCoast(RandomMapGenerator& map)
    {
        std::map<std::pair<int,int>,int> vertices;
        std::set<std::pair<int,int>> anchors;
        ForCells(map,[&](MapCell*c,int x,int y){
            if(map.decorativeTerrain_.empty() || (map.decorativeTerrain_[x+map.size_.workSide*y]&3)!=3)return;
            CheckCompleteTerrainImage(map,x,y);
            const auto* a=map.TileCellAttrAt(c->IsoTileTypeIndex,0);
            if(!a || a->cellsInX<1 || a->cellsInY<1)return;
            const int w=a->cellsInX,h=a->cellsInY,ax=x-c->Height%w,ay=y-c->Height/w;
            if(!anchors.emplace(ax,ay).second)return;
            const auto dry=[&](int dx,int dy){const auto* q=map.TileCellAttrAt(c->IsoTileTypeIndex,dx+dy*w);return q && q->terrainType==14?1:-1;};
            const auto join=[&](int vx,int vy,int one,int two){
                const int value=one==two?one:0;
                const auto prior=vertices.emplace(std::make_pair(vx,vy),value);
                Check(prior.second || prior.first->second==value,"actual shore edges agree at every unit vertex, including offset joins");
            };
            for(int dx=0;dx<=w;++dx) {
                const int l=(std::max)(0,dx-1),r=(std::min)(w-1,dx);
                join(ax+dx,ay,dry(l,0),dry(r,0));join(ax+dx,ay+h,dry(l,h-1),dry(r,h-1));
            }
            for(int dy=1;dy<h;++dy) {
                join(ax,ay+dy,dry(0,dy-1),dry(0,dy));join(ax+w,ay+dy,dry(w-1,dy-1),dry(w-1,dy));
            }
        });
        // An independent image on the water side must also agree, including
        // ordinary 1x1 sea cells that were already present before placement.
        for(const auto& v:vertices)for(int dy=-1;dy<=0;++dy)for(int dx=-1;dx<=0;++dx) {
            const auto* c=map.GetCellAt(v.first.first+dx,v.first.second+dy);
            if(c && map.IsWaterTile(c))Check(v.second==-1,"shore boundary closes against surrounding sea without a one-cell tooth");
        }
    }

    void CheckMicroCliffConnections(RandomMapGenerator& map)
    {
        struct End {int x,y,d,side;};
        struct Link {End ends[2];};
        std::map<int,Link> links;
        const auto ini=rampDir.parent_path().parent_path()/"ConnectedTileDrawer.ini";
        Check(std::filesystem::exists(ini),"editor cliff connection configuration is available");
        for(int index=0;index<25;++index) {
            const std::wstring section=L"CliffSet."+std::to_wstring(index);wchar_t tiles[128]={};
            GetPrivateProfileStringW(section.c_str(),L"TileIndices",L"",tiles,128,ini.c_str());
            Link link{};
            for(int k=0;k<2;++k) {
                const std::wstring key=L"ConnectionPoint"+std::to_wstring(k);wchar_t xy[64]={},side[32]={};
                GetPrivateProfileStringW(section.c_str(),key.c_str(),L"",xy,64,ini.c_str());
                swscanf_s(xy,L"%d,%d",&link.ends[k].x,&link.ends[k].y);
                link.ends[k].d=GetPrivateProfileIntW(section.c_str(),(key+L".Direction").c_str(),-1,ini.c_str())/2;
                GetPrivateProfileStringW(section.c_str(),(key+L".Side").c_str(),L"",side,32,ini.c_str());
                link.ends[k].side=std::wstring(side)==L"Back"?2:1;
            }
            wchar_t* token=nullptr;
            for(auto* v=wcstok_s(tiles,L",",&token);v;v=wcstok_s(nullptr,L",",&token))links[_wtoi(v)+1]=link;
        }
        struct Port {int piece,d;};
        std::map<std::tuple<int,int,int>,std::vector<Port>> ports;
        std::set<std::pair<int,int>> anchors;std::vector<std::vector<int>> graph;
        const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        ForCells(map,[&](MapCell*c,int x,int y){
            if(!map.IsCliffFamilyTile(c) || map.decorativeTerrain_.empty() || !(map.decorativeTerrain_[x+map.size_.workSide*y]&3))return;
            const int slot=c->IsoTileTypeIndex-map.shoreTileIndex_+1;const auto* a=map.TileCellAttrAt(c->IsoTileTypeIndex,0);
            const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX;
            if(!anchors.emplace(ax,ay).second)return;
            const int id=static_cast<int>(graph.size());graph.emplace_back();
            Check(links.count(slot)!=0,"generated cliff piece has editor connection metadata");
            for(const auto& e:links[slot].ends)ports[{2*(ax+e.x)+dx[e.d],2*(ay+e.y)+dy[e.d],e.side}].push_back({id,e.d});
        });
        for(const auto& entry:ports) {
            const auto& ends=entry.second;
            Check(ends.size()==2 && (ends[0].d^2)==ends[1].d,"every micro cliff endpoint meets the opposite direction and the same front/back side");
            if(ends.size()==2){graph[ends[0].piece].push_back(ends[1].piece);graph[ends[1].piece].push_back(ends[0].piece);}
        }
        if(graph.empty()){Check(false,"micro cliff has a boundary");return;}
        std::set<int> seen{0};std::vector<int> queue{0};
        for(size_t i=0;i<queue.size();++i)for(int id:graph[queue[i]])if(seen.insert(id).second)queue.push_back(id);
        Check(seen.size()==graph.size(),"all micro cliff pieces form a single closed boundary rather than disconnected scraps");
    }

    void CheckMicroSlopeVertices(RandomMapGenerator& map)
    {
        static const int corners[19][4]={{0,0,0,0},{0,1,1,0},{0,0,1,1},{1,0,0,1},{1,1,0,0},
            {0,0,1,0},{0,0,0,1},{1,0,0,0},{0,1,0,0},{0,1,1,1},{1,0,1,1},{1,1,0,1},{1,1,1,0},
            {0,1,2,1},{1,0,1,2},{2,1,0,1},{1,2,1,0},{0,1,0,1},{1,0,1,0}};
        std::map<std::pair<int,int>,int> vertices;
        ForCells(map,[&](MapCell*c,int x,int y){
            if(!c->SlopeIndex)return;
            const auto* a=map.TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            Check(a && a->hasFrame && a->rampType==c->SlopeIndex,"ordinary micro slope uses the matching real TMP ramp");
            for(int k=0;k<4;++k) {
                const auto v=std::make_pair(x+(k==1 || k==2),y+(k>=2));
                const int z=c->Level+corners[c->SlopeIndex][k];
                const auto prior=vertices.emplace(v,z);
                Check(prior.second || prior.first->second==z,"adjacent ordinary slopes share identical vertex heights");
            }
        });
        for(const auto& v:vertices)for(int k=0;k<4;++k) {
            const auto* c=map.GetCellAt(v.first.first-(k==1 || k==2),v.first.second-(k>=2));
            if(c && !map.IsCliffFamilyTile(c) && !c->SlopeIndex)
                Check(c->Level==v.second,"ordinary slope outer vertices preserve the flat plateau and cliff rim");
        }
    }

    void MicroReferenceConnections()
    {
        // Preserve the two corrected historical height-field inputs. The new
        // endpoint-growth generator has its own independent topology checks.
        for(int theater:TestTheaters())for(uint32_t seed:{3u,11u}) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,42,theater);LoadTheaterFixture(*map,theater);
            const int x=map->size_.mapWidth,y=map->size_.mapHeight,base=4;
            ForCells(*map,[&](MapCell*c,int cx,int cy){c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;c->Level=base;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(cx,cy)=WorkCell();});
            bool placed=false;
            for(int attempt=0;attempt<12 && !placed;++attempt)placed=map->TryDecorativeTerrain(x,y,0,map->CoordHash(attempt,0,seed),4,false);
            Check(placed,"historical micro reference input builds");
            if(seed==3) {
                    const auto* join=map->GetCellAt(x-2,y+1);const auto* floor=map->GetCellAt(x-1,y+1);
                    Check(join->IsoTileTypeIndex==map->shoreTileIndex_+32 && floor->IsoTileTypeIndex==0 && floor->Level==base+4,
                          "seed 3 retains the stepped back edge with C33 and a dry interior, as in the corrected reference");
                }
            if(seed==11) {
                    const int diagonal=map->GetCellAt(x+1,y+2)->IsoTileTypeIndex-map->shoreTileIndex_;
                    Check(diagonal>=8 && diagonal<=10
                        && map->GetCellAt(x+2,y+1)->IsoTileTypeIndex==map->shoreTileIndex_+33
                        && map->GetCellAt(x+3,y+1)->IsoTileTypeIndex==map->shoreTileIndex_+38,
                          "seed 11 retains its long diagonal and joins C34 to the concave corner in the corrected reference");
                }
            CheckMicroCliffConnections(*map);
        }
    }

    void MicroFreedom()
    {
        {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map);
            for (int first : {map->shoreTileIndex_,map->shorePieces_})
                for(int i=0;i<40;++i)if(first+i>=0 && static_cast<size_t>(first+i)<map->tileCellAttrs_.size())
                    map->tileCellAttrs_[first+i].clear();
            const auto before=Fingerprint(*map);const auto rng=map->RNG();
            map->AddDecorativeTerrain();
            Check(Fingerprint(*map)==before && map->decorativeTerrain_.empty()
                && map->decorativeHighlands_==0 && map->decorativePits_==0 && map->decorativeIslands_==0,
                "absent cliff and shore artwork leaves terrain unchanged without searching impossible contours");
            R250Random expected=rng,actual=map->RNG();
            Check(expected.Next()==actual.Next(),"missing micro art does not consume terrain RNG");
        }
        std::set<std::string> silhouettes[3];std::set<int> areas;
        int placed[3]={},trees=0,rocks=0,bumps=0,dips=0;
        for(int theater:TestTheaters()) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,42,theater);LoadTheaterFixture(*map,theater);
            const int x=map->size_.mapWidth,y=map->size_.mapHeight,side=map->size_.workSide;
            for(int kind=0;kind<3;++kind)for(uint32_t seed=0;seed<32;++seed) {
                const int base=kind==0 && seed>=16?8:4;
                map->decorativeTerrain_.clear();map->cliffStamps_.clear();map->terrainObjects_.clear();
                map->decorativeHighlands_=map->decorativePits_=map->decorativeIslands_=0;
                // Each sample is an isolated placement on a four-level shelf.
                // A pit needs an earned allowance as it would on a real map.
                map->baseLevel_=0;
                if(kind==1) map->decorativeHighlands_=3;
                ForCells(*map,[&](MapCell*c,int cx,int cy){
                    c->IsoTileTypeIndex=kind==2?map->waterTileIndex_+8:0;
                    c->Height=0;c->SlopeIndex=0;c->Level=base;c->OverlayTypeIndex=-1;c->AltFlags=0;
                    map->WorkAt(cx,cy)=WorkCell();
                });
                const auto before=Fingerprint(*map);const auto rng=map->RNG();
                if(!map->PlaceDecorativeTerrain(x,y,kind,seed)) {
                    Check(before==Fingerprint(*map),"failed free contour rolls back every terrain cell");continue;
                }
                ++placed[kind];
                int floor=0,c34=0,c12=0,l=10000,t=10000;std::set<std::pair<int,int>> dry;
                ForCells(*map,[&](MapCell*c,int cx,int cy){
                    if(map->decorativeTerrain_.empty() || !map->decorativeTerrain_[cx+side*cy])return;
                    const auto* attr=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                    bool inside=kind==2?(attr && attr->terrainType==14):c->Level==base+(kind==1?-4:4);
                    if(inside){dry.emplace(cx,cy);l=(std::min)(l,cx);t=(std::min)(t,cy);}
                    floor+=inside && !map->IsCliffFamilyTile(c);
                    c34+=c->IsoTileTypeIndex==map->shoreTileIndex_+33;
                    c12+=c->IsoTileTypeIndex>=map->shoreTileIndex_+11 && c->IsoTileTypeIndex<=map->shoreTileIndex_+13;
                });
                // TerrainType 14 is the fully dry sand within the real shore TMPs.
                if(kind==2) {
                    dry.clear();l=t=10000;
                    ForCells(*map,[&](MapCell*c,int cx,int cy){const auto*a=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                        if(a && a->terrainType==14){dry.emplace(cx,cy);l=(std::min)(l,cx);t=(std::min)(t,cy);}});
                    areas.insert(static_cast<int>(dry.size()));Check(dry.size()>=4 && dry.size()<=16,"free island dry area stays within four to sixteen cells");
                }
                std::string shape;
                for(const auto& p:dry)shape+=std::to_string(p.first-l)+","+std::to_string(p.second-t)+";";
                silhouettes[kind].insert(shape);
                if(kind!=2)Check(floor>=(kind==1?4:2),"free cliffs and pits retain connected flat interior ground");
                else CheckMicroCoast(*map);
                if(kind==1)Check(c34>0,"pit back joins use C34 instead of repeated low C12-C14 walls");
                map->FinalTerrainAudit();Check(map->terrainAudit_.cliffPartial==0,"free micro contours retain complete cliff images");
                if(kind!=2)CheckMicroCliffConnections(*map);
                map->GenerateOrganicHills(true);
                map->DressDecorativeTerrain();
                int localTrees=0,localRocks=0,localSlopes=0;
                for(const auto&o:map->terrainObjects_) {
                    const auto*c=map->GetCellAt(o.coords.X,o.coords.Y);const auto*a=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                    Check(!map->IsWaterTile(c) && !map->IsCliffFamilyTile(c) && (!a || (map->LandTypeFromTerrainType(a->terrainType)!=2 && (!map->IsShoreTile(c) || a->terrainType==14))),"micro objects stand on actual dry land");
                    Check(std::strncmp(o.typeName, "TREE", 4) == 0,
                          "micro rock variants never enter the terrain object list");
                    ++localTrees;
                }
                const auto occupied = map->OccupiedLandCells(map->CaptureTerrainConnections());
                ForCells(*map, [&](MapCell* cell, int cx, int cy) {
                    localSlopes += cell->SlopeIndex != 0;
                    dips += cell->SlopeIndex != 0 && cell->Level == 11;
                    if (!map->IsRockOverlay(cell->OverlayTypeIndex))
                        return;
                    const auto& type = map->overlayTypes_[cell->OverlayTypeIndex];
                    const auto* frame = map->TileCellAttrAt(cell->IsoTileTypeIndex, cell->Height);
                    Check(type.name.compare(0, 5, kind == 2 ? "SROCK" : "TROCK") == 0
                          && cell->OverlayData == 0 && occupied.count({cx, cy}),
                          "micro rocks use the registered overlay and occupy their route cell");
                    Check(!map->IsWaterTile(cell) && !map->IsCliffFamilyTile(cell)
                          && (!map->IsShoreTile(cell) || (frame && frame->terrainType == 14)),
                          "micro rock overlays stand on actual dry land");
                    ++localRocks;
                });
                CheckMicroSlopeVertices(*map);
                trees+=localTrees;rocks+=localRocks;bumps+=localSlopes;
                const auto count=map->terrainObjects_.size();const auto fingerprint=Fingerprint(*map);
                map->GenerateOrganicHills(true);
                map->DressDecorativeTerrain();Check(map->terrainObjects_.size()==count && Fingerprint(*map)==fingerprint,"micro dressing is idempotent");
                map->RecalculateCellAttributes();CheckHeightRange(*map);CheckMicroSlopeVertices(*map);
                map->PruneTerrainTrees();Check(map->terrainObjects_.size()==count,"dry shore trees and rocks survive final pruning");
                R250Random expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"free contours and dressing leave the main RNG unchanged");
                if(theater==0 && seed<32) {
                    const auto dir=rampDir.parent_path().parent_path().parent_path()/"MapGenerator"/"Release"/"IslandQA"/"Freedom";
                    std::filesystem::create_directories(dir);
                    std::ofstream dump(dir/(std::to_string(kind)+"-"+std::to_string(seed)+".txt"));
                    ForCells(*map,[&](MapCell*c,int cx,int cy){if(std::abs(cx-x)<=11 && std::abs(cy-y)<=11)dump<<cx<<' '<<cy<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
                }
                std::printf("freedom theater=%d kind=%d seed=%u dry=%zu floor=%d C34=%d C12=%d objects=%zu slopes=%d\n",theater,kind,seed,dry.size(),floor,c34,c12,count,localSlopes);
            }
        }
        for(int k=0;k<3;++k)std::printf("freedom kind=%d accepted=%d unique=%zu\n",k,placed[k],silhouettes[k].size());
        std::printf("freedom areas=%zu trees=%d rocks=%d slope-cells=%d\n",areas.size(),trees,rocks,bumps);
        Check(placed[0]>=20*TestTheaters().size() && placed[1]>=20*TestTheaters().size() && placed[2]>=20*TestTheaters().size(),"free connected contours place reliably in every requested theater");
        Check(silhouettes[0].size()>=20 && silhouettes[1].size()>=20 && silhouettes[2].size()>=16,"free outlines have substantial shape variety");
        Check(areas.size()>=7 && *areas.begin()==4 && *areas.rbegin()==16 && trees>0 && rocks>0 && bumps>0 && dips>0,"free micro terrain has intermediate sizes, objects and ordinary slopes");
    }

    void MicroPlateauBalance()
    {
        using MapGenConnections::Issue;
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto output=root/"MapGenerator/Release/MicroPlateauQA";
        std::filesystem::create_directories(output);
        const bool baseline=std::getenv("RMG_MICRO_BALANCE_BASELINE")!=nullptr;
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        int plateauHighlands=0,plateauPits=0,validReliefInputs=0;
        for(uint32_t seed:{3637062u,869380406u,37684046u,32241671u}) {
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
            settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,100,seed==3637062u?50:60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;
            cfg.landType=RmLandType::Inland;cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount;cfg.connectivity=56;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"plateau decoration distribution input initializes");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();
            const int side=map->size_.workSide;std::vector<int> levels(static_cast<size_t>(side)*side,-1);
            ForCells(*map,[&](MapCell*c,int x,int y){levels[x+side*y]=c->Level;});
            const auto name=std::to_string(seed);const auto original=output/(name+"-input.state");
            if(!std::filesystem::exists(original))WriteConnectionState(*map,original);
            WriteConnectionState(*map,output/(name+"-current-input.state"));
            const auto originalAudit = map->AuditTerrainConnections();
            const int originalIncomplete = IncompleteStructuralImages(*map);
            validReliefInputs += originalAudit.HardErrors() == 0;
            const auto originalMarks = map->decorativeTerrain_;
            const int earlierHighlands = map->decorativeHighlands_, earlierPits = map->decorativePits_;
            const auto rng=map->RNG();const auto started=GetTickCount64();map->AddDecorativeTerrain();
            std::printf("MICRO-BALANCE-TIME seed=%u ms=%llu\n",seed,GetTickCount64()-started);
            int counts[2][2]={};std::vector<uint8_t> seen(levels.size(),0);std::ofstream features(output/(name+(baseline?"-before-features.txt":"-after-features.txt")));
            const auto newKind = [&](size_t index) {
                if (index < originalMarks.size() && (originalMarks[index]&3)) return 0;
                return map->decorativeTerrain_[index]&3;
            };
            for(size_t index=0;index<map->decorativeTerrain_.size();++index) {
                const int kind=newKind(index);if(!kind || kind==3 || seen[index])continue;
                const int plane=levels[index];const bool elevated=plane>map->baseLevel_;
                std::vector<int> group{static_cast<int>(index)};seen[index]=1;
                for(size_t q=0;q<group.size();++q)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
                    const int x=group[q]%side+dx,y=group[q]/side+dy;if(!map->GetCellAt(x,y))continue;const int next=x+side*y;
                    if(seen[next] || newKind(next)!=kind)continue;
                    seen[next]=1;group.push_back(next);
                }
                ++counts[elevated?1:0][kind-1];
                Check(kind==1?plane+4<=RandomMapGenerator::kMaxTerrainLevel:plane>=4,"micro features respect the original plateau's usable height range");
                features<<kind<<' '<<group.front()%side<<' '<<group.front()/side<<' '<<plane<<' '<<group.size()<<'\n';
            }
            plateauHighlands+=counts[1][0];plateauPits+=counts[1][1];
            std::printf("MICRO-BALANCE seed=%u low-high=%d low-pit=%d plateau-high=%d plateau-pit=%d\n",seed,counts[0][0],counts[0][1],counts[1][0],counts[1][1]);
            const int placements[]{map->decorativeHighlands_-earlierHighlands,map->decorativePits_-earlierPits};
            for (int kind = 0; kind < 2; ++kind) {
                const int islands = counts[0][kind]+counts[1][kind];
                // Adjacent native features can belong to one connected
                // component. Basin marks from relief predate this pass.
                Check(islands <= placements[kind] && (islands == 0) == (placements[kind] == 0),
                    "new decorative terrain accounts for the successful placements");
            }
            Check(map->decorativePits_ <= map->decorativeHighlands_ / 3,
                "decorative pits consume an allowance earned by committed decorative highlands");
            auto actual=map->RNG(),expected=rng;Check(actual.Next()==expected.Next(),"feature distribution consumes no main terrain RNG");
            const auto decorated = map->CaptureTerrainConnections();
            const auto marked = map->decorativeTerrain_;
            map->AddDecorativeTerrain();
            const auto later = map->CaptureTerrainConnections();
            Check(std::all_of(decorated.cells.begin(),decorated.cells.end(),[&](const auto& entry) {
                const auto& [at,cell] = entry;
                const size_t index = at.first+side*at.second;
                if (index >= marked.size() || !(marked[index]&3)) return true;
                const auto& revised = later.cells.at(at);
                return std::tie(cell.tile,cell.sub,cell.level,cell.ramp) == std::tie(revised.tile,revised.sub,revised.level,revised.ramp);
            }),"a later ornament pass preserves every already placed decorative frame");
            map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();
            const auto audit=map->AuditTerrainConnections();
            if (originalAudit.HardErrors() == 0) {
                Check(audit.HardErrors()==0 && IncompleteStructuralImages(*map)==0,
                    "a valid relief input retains every final terrain hard constraint");
            } else {
                // This legacy driver can continue from a rejected region
                // layout. Production generation retries it before adding
                // decoration. Check that its existing defects do not spread.
                // Normalizing the terrain can shift both sides of an edge
                // and change its surface art. Compare the height difference.
                const auto witness = [](const Issue& issue) {
                    return std::make_tuple(issue.code,issue.x,issue.y,issue.expected-issue.actual);
                };
                std::multiset<decltype(witness(Issue{}))> inherited;
                for (const auto& issue : originalAudit.issues) if (issue.hard) inherited.insert(witness(issue));
                bool preserved = IncompleteStructuralImages(*map) <= originalIncomplete;
                for (const auto& issue : audit.issues) if (issue.hard) {
                    const auto prior = inherited.find(witness(issue));
                    if (prior == inherited.end()) preserved = false;
                    else inherited.erase(prior);
                }
                Check(preserved,"decoration adds no hard defects to the rejected relief fixture");
                std::printf("MICRO-BALANCE-REJECTED-RELIEF seed=%u before=%d after=%d\n",seed,originalAudit.HardErrors(),audit.HardErrors());
            }
            const auto suffix=baseline?"-before":"-after";std::ofstream(output/(name+suffix+".json"))<<audit.Json();
            std::ofstream dump(output/(name+suffix+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
        }
        std::printf("MICRO-BALANCE-TOTAL plateau-high=%d plateau-pit=%d\n",plateauHighlands,plateauPits);
        Check(validReliefInputs > 0,"the decoration regression includes valid native relief inputs");
        Check(plateauHighlands>0 && plateauPits>0,"maps with sufficient highlands still receive raised and sunken decoration on existing plateaus");
        for(int level:{0,8,12}) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(314159u,0,100,0);cfg.overrideMapWidth=80;cfg.overrideMapHeight=120;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"micro height-limit distribution initializes");LoadRampAttrs(*map);map->baseLevel_=0;
            ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=level;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=map->WorkAt(x,y).Byte(71)=0;});
            map->AddDecorativeTerrain();
            if(level==0)Check(map->decorativeHighlands_>0 && map->decorativePits_==0,"zero-level ground only receives raised cliffs");
            else if(level==12)Check(map->decorativeHighlands_==0 && map->decorativePits_==0,
                "without room for a single highland there is no pit allowance");
            else Check(map->decorativeHighlands_>=3 && map->decorativePits_==1,
                "flat elevated ground uses the earned allowance of one pit for three highlands");
            Check(map->AuditTerrainConnections().HardErrors()==0 && IncompleteStructuralImages(*map)==0,"distribution at each height limit retains complete connected images");CheckHeightRange(*map);
            std::printf("MICRO-BALANCE-LIMIT level=%d high=%d pit=%d\n",level,map->decorativeHighlands_,map->decorativePits_);
        }
    }

    void OrganicHillsSamples()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const char* densityText=std::getenv("RMG_SLOPE_DENSITY");
        const int density=densityText?std::atoi(densityText):50;
        const char* hillsOutput=std::getenv("RMG_HILLS_OUTPUT");
        const auto output=hillsOutput?root/hillsOutput:densityText?root/"MapGenerator/Release/SlopeContourQA"/("Density-"+std::to_string(density)):root/"MapGenerator/Release/OrganicHillsQA";
        const auto fixtures=root/"MapGenerator/Tests/Fixtures/OrganicHills";
        std::filesystem::create_directories(output);std::filesystem::create_directories(fixtures);
        const bool baseline=std::getenv("RMG_HILLS_BASELINE")!=nullptr;
        int totalSlopes=0,totalLong=0,totalParallel=0;
        int totalStyleSlopes=0,totalStyleLong=0,totalStyleParallel=0;
        unsigned directions=0;
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        for(int sample=0;sample<7;++sample) {
            const uint32_t seed=sample<4?std::vector<uint32_t>{3637062u,869380406u,37684046u,32241671u}[sample]:7319u+sample;
            const auto name=sample<4?std::to_string(seed):"flat-"+std::to_string(sample);
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,sample<4?100:0,sample==0?50:sample<4?60:0);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;
            cfg.landType=RmLandType::Inland;cfg.global.cliffDensity=sample<4?100:0;cfg.global.waterAmount=cfg.waterAmount;cfg.connectivity=56;cfg.overrideMapWidth=sample<4?100:80;cfg.overrideMapHeight=sample<4?150:80;
            if(sample>=4)cfg.global.ruggedness=20+(sample-4)*40;
            cfg.slopeDensity=density;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"ordinary hills sample initializes");LoadRampAttrs(*map);
            const auto state=fixtures/(name+".bin");
            std::vector<std::string> objectNames,structureNames,houseNames;
            if(baseline && !std::filesystem::exists(state)) {
                if(sample<4) {map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->RefineConnectedTiles(false);map->AddDecorativeTerrain();}
                else {
                    map->baseLevel_=sample==6?8:0;
                    ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=map->baseLevel_;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=map->WorkAt(x,y).Byte(71)=0;});
                    const int x=map->size_.mapWidth,y=map->size_.mapHeight;
                    map->RecordPlacedBuilding({static_cast<int16_t>(x-12),static_cast<int16_t>(y-9)},"CAAIRP",3,3);
                    map->RecordPlacedBuilding({static_cast<int16_t>(x+11),static_cast<int16_t>(y+7)},"CAOILD",2,2);
                }
                std::ofstream out(state,std::ios::binary);const auto write=[&](const auto& v){out.write(reinterpret_cast<const char*>(&v),sizeof(v));};
                const uint32_t magic=0x4F484C31;write(magic);write(map->size_.workSide);write(map->baseLevel_);write(map->rng_);
                out.write(reinterpret_cast<const char*>(map->workCells_),map->size_.workSide*map->size_.workSide*sizeof(WorkCell));
                std::vector<MapCell> cells;ForCells(*map,[&](MapCell*c,int,int){cells.push_back(*c);});uint32_t count=static_cast<uint32_t>(cells.size());write(count);out.write(reinterpret_cast<const char*>(cells.data()),count*sizeof(MapCell));
                count=static_cast<uint32_t>(map->decorativeTerrain_.size());write(count);out.write(reinterpret_cast<const char*>(map->decorativeTerrain_.data()),count);
                count=static_cast<uint32_t>(map->startingPoints_.size());write(count);for(const auto& p:map->startingPoints_)write(p);
                count=static_cast<uint32_t>(map->terrainObjects_.size());write(count);for(const auto& o:map->terrainObjects_){write(o.coords);char name[64]={};strncpy_s(name,o.typeName,63);out.write(name,64);}
                count=static_cast<uint32_t>(map->structures_.size());write(count);for(const auto& o:map->structures_){write(o.coords);write(o.facing);char type[64]={},house[64]={};strncpy_s(type,o.typeName,63);strncpy_s(house,o.houseName,63);out.write(type,64);out.write(house,64);}
                Check(static_cast<bool>(out),"the complete pre-hill field and object identities are frozen");
            }
            const auto load=[&]() {
                std::ifstream in(state,std::ios::binary);const auto read=[&](auto& v){in.read(reinterpret_cast<char*>(&v),sizeof(v));};uint32_t magic=0,count=0;int side=0;read(magic);read(side);read(map->baseLevel_);read(map->rng_);
                Check(magic==0x4F484C31 && side==map->size_.workSide,"the immutable ordinary hill input matches its map");if(magic!=0x4F484C31 || side!=map->size_.workSide)return false;
                in.read(reinterpret_cast<char*>(map->workCells_),side*side*sizeof(WorkCell));read(count);for(uint32_t n=0;n<count;++n){MapCell c;read(c);*map->GetCellAt(c.MapCoords&0xffff,static_cast<uint32_t>(c.MapCoords)>>16)=c;}
                read(count);map->decorativeTerrain_.resize(count);in.read(reinterpret_cast<char*>(map->decorativeTerrain_.data()),count);
                read(count);map->startingPoints_.resize(count);for(auto& p:map->startingPoints_)read(p);
                read(count);objectNames.resize(count);map->terrainObjects_.clear();for(uint32_t n=0;n<count;++n){CellStruct c;char name[64]={};read(c);in.read(name,64);objectNames[n]=name;map->terrainObjects_.emplace_back(c,objectNames[n].c_str());}
                read(count);structureNames.resize(count);houseNames.resize(count);map->structures_.clear();for(uint32_t n=0;n<count;++n){CellStruct c;int facing;char type[64]={},house[64]={};read(c);read(facing);in.read(type,64);in.read(house,64);structureNames[n]=type;houseNames[n]=house;map->structures_.emplace_back(c,structureNames[n].c_str(),houseNames[n].c_str(),facing);}
                map->connectionRefineValid_[0]=map->connectionRefineValid_[1]=false;
                Check(static_cast<bool>(in),"frozen hill input loads completely without serialized pointers");return static_cast<bool>(in);
            };
            if(!load())continue;
            const int styleSide=map->size_.workSide;
            std::vector<uint8_t> styleMask(static_cast<size_t>(styleSide)*styleSide,0);
            const auto excludeStyle=[&](int x,int y) {for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)if(map->GetCellAt(x+xx,y+yy))styleMask[x+xx+styleSide*(y+yy)]=1;};
            ForCells(*map,[&](MapCell*c,int x,int y){if(!map->IsMorphableTile(c->IsoTileTypeIndex) || c->OverlayTypeIndex>=0 || (c->AltFlags&AltCellFlags_ContainsBuilding) || map->WorkAt(x,y).Byte(69))excludeStyle(x,y);});
            for(const auto& object:map->terrainObjects_)excludeStyle(object.coords.X,object.coords.Y);
            const auto dump=[&](const std::string& suffix) {std::ofstream out(output/(name+suffix+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});};
            if(baseline)dump("-input");
            std::vector<unsigned long long> times;uint64_t resultHash=0;
            for(int repeat=0;repeat<3;++repeat) {
                if(!load())break;const auto started=GetTickCount64();map->PlanLandStructure();times.push_back(GetTickCount64()-started);
                const auto fingerprint=Fingerprint(*map);if(repeat)Check(fingerprint==resultHash,"three identical frozen hill inputs produce identical terrain");resultHash=fingerprint;
            }
            if(times.size()!=3)continue;std::sort(times.begin(),times.end());
            const std::string suffix=baseline?"-before":"-after";dump(suffix);
            int slopes=0,steeps=0,longCells=0,parallelCells=0;const int side=map->size_.workSide;
            std::vector<int> distance(static_cast<size_t>(side)*side,10000);std::vector<std::pair<int,int>> queue;
            ForCells(*map,[&](MapCell*c,int x,int y){if(map->IsCliffFamilyTile(c) || map->IsShoreTile(c)){distance[x+side*y]=0;queue.emplace_back(x,y);}});
            for(size_t q=0;q<queue.size();++q)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){const int x=queue[q].first+dx,y=queue[q].second+dy;if(map->GetCellAt(x,y) && distance[x+side*y]>distance[queue[q].first+side*queue[q].second]+1){distance[x+side*y]=distance[queue[q].first+side*queue[q].second]+1;queue.emplace_back(x,y);}}
            const auto ordinary=[&](const MapCell*c){return c && c->SlopeIndex>0 && c->SlopeIndex<19 && !map->IsBigRampPiece(c) && !map->IsCliffFamilyTile(c) && !map->IsShoreTile(c);};
            ForCells(*map,[&](MapCell*c,int x,int y){if(!ordinary(c))return;++slopes;const int s=c->SlopeIndex;if(s>4)return;const int dx=s==2 || s==4,dy=1-dx;const auto* prior=map->GetCellAt(x-dx,y-dy);if(ordinary(prior) && prior->SlopeIndex==s && prior->Level==c->Level)return;
                std::vector<std::pair<int,int>> line;for(int step=0;;++step){const int xx=x+step*dx,yy=y+step*dy;const auto*n=map->GetCellAt(xx,yy);if(!ordinary(n) || n->SlopeIndex!=s || n->Level!=c->Level)break;line.emplace_back(xx,yy);}
                if(line.size()<8)return;longCells+=static_cast<int>(line.size());bool parallel=true;const int d=distance[x+side*y];for(const auto&xy:line)parallel&=d>=2 && d<=6 && std::abs(distance[xy.first+side*xy.second]-d)<=1;if(parallel)parallelCells+=static_cast<int>(line.size());
            });
            ForCells(*map,[&](MapCell*c,int,int){steeps+=ordinary(c) && c->SlopeIndex>=13 && c->SlopeIndex<=16;});
            int styleSlopes=0,styleLong=0,styleParallel=0;
            const auto styleOrdinary=[&](const MapCell*c,int x,int y){return ordinary(c) && !styleMask[x+side*y];};
            ForCells(*map,[&](MapCell*c,int x,int y){
                if(!styleOrdinary(c,x,y))return;++styleSlopes;const int s=c->SlopeIndex;if(s>4)return;
                const int dx=s==2 || s==4,dy=1-dx;const auto* prior=map->GetCellAt(x-dx,y-dy);
                if(styleOrdinary(prior,x-dx,y-dy) && prior->SlopeIndex==s && prior->Level==c->Level)return;
                std::vector<std::pair<int,int>> line;
                for(int step=0;;++step){const int xx=x+step*dx,yy=y+step*dy;const auto*n=map->GetCellAt(xx,yy);if(!styleOrdinary(n,xx,yy) || n->SlopeIndex!=s || n->Level!=c->Level)break;line.emplace_back(xx,yy);}
                if(line.size()<8)return;styleLong+=static_cast<int>(line.size());bool parallel=true;
                const int d=distance[x+side*y];for(const auto& xy:line)parallel&=d>=2 && d<=6 && std::abs(distance[xy.first+side*xy.second]-d)<=1;
                if(parallel)styleParallel+=static_cast<int>(line.size());
            });
            totalStyleSlopes+=styleSlopes;totalStyleLong+=styleLong;totalStyleParallel+=styleParallel;
            totalSlopes+=slopes;totalLong+=longCells;totalParallel+=parallelCells;
            ForCells(*map,[&](MapCell*c,int x,int y){if(!ordinary(c))return;for(int d=0;d<4;++d){const int dx[4]={1,0,-1,0},dy[4]={0,1,0,-1};const auto*n=map->GetCellAt(x+dx[d],y+dy[d]);if(n && map->IsCliffFamilyTile(n) && !map->IsBigRampPiece(n))directions|=1u<<d;}});
            const auto audit=map->AuditTerrainConnections();std::ofstream(output/(name+suffix+".json"))<<audit.Json();
            std::ofstream metrics(output/(name+suffix+"-metrics.json"));metrics<<"{\"slopes\":"<<slopes<<",\"steep\":"<<steeps<<",\"long_cells\":"<<longCells<<",\"parallel_cells\":"<<parallelCells<<",\"median_ms\":"<<times[1]<<",\"input_hash\":"<<resultHash<<",\"hard_errors\":"<<audit.HardErrors()<<"}\n";
            std::printf("ORGANIC-HILLS name=%s baseline=%d slopes=%d long=%d parallel=%d median-ms=%llu hard=%d\n",name.c_str(),baseline?1:0,slopes,longCells,parallelCells,times[1],audit.HardErrors());
            if(!baseline)Check(audit.HardErrors()==0 && IncompleteStructuralImages(*map)==0,"the complete frozen hill output passes all terrain constraints");
        }
        if(!baseline && !densityText) {
            std::ifstream reference(fixtures/"baseline-style.tsv");int oldSlopes=0,oldLong=0,oldParallel=0,a,b,c;std::string name;
            while(reference>>name>>a>>b>>c){oldSlopes+=a;oldLong+=b;oldParallel+=c;}
            Check(oldSlopes>0 && totalStyleSlopes>=oldSlopes*.8,"organic hills retain at least eighty percent of the frozen baseline slope coverage outside fixed boundaries");
            Check(totalStyleLong<=oldLong*.6 && totalStyleParallel<=oldParallel*.6,"unforced long axial contours and parallel bands each decrease at least forty percent");
            Check(directions==15,"ordinary slopes meet actual cliff frames directly in all four directions");
            std::printf("ORGANIC-STYLE slopes=%d/%d long=%d/%d parallel=%d/%d cliff-directions=%u\n",totalStyleSlopes,oldSlopes,totalStyleLong,oldLong,totalStyleParallel,oldParallel,directions);
        }
    }

    void CliffContourSilhouettes()
    {
        const bool baseline=std::getenv("RMG_RELIEF_BASELINE")!=nullptr;
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto output=root/"MapGenerator/Release/ReliefRiverQA"/(baseline?"Cliff-before":"Cliff-after");
        std::filesystem::create_directories(output);
        for(uint32_t seed:{3u,42u,7319u}) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,seed);LoadTheaterFixture(*map,0);
            map->terrainObjects_.clear();map->structures_.clear();map->decorativeTerrain_.clear();map->plannedCliffExits_.clear();
            map->config_.connectivity=0;map->baseLevel_=0;map->globalOptions_.cliffDensity=100;
            const int cx=map->size_.mapWidth,cy=map->size_.mapHeight;
            ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=(x-cx)*(x-cx)/324.0+(y-cy)*(y-cy)/289.0<=1?4:0;c->OverlayTypeIndex=-1;c->AltFlags=0;});
            map->SmoothCliffShape();map->TrimUnwallableCliffRim();
            const auto input=output/(std::to_string(seed)+"-input.txt");
            {std::ofstream out(input);ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
            const auto random=map->RNG();map->VaryCliffRuns();
            auto actual=map->RNG(),expected=random;Check(actual.Next()==expected.Next(),"visible cliff shaping uses its independent deterministic random stream");
            map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->RepairRampCliffCorners();map->RefineConnectedTiles(false);
            const auto audit=map->AuditTerrainConnections();
            Check(audit.HardErrors()==0 && IncompleteStructuralImages(*map)==0,"the actual painted silhouette has no overlap, open connection or filler ring");
            const auto name=std::to_string(seed);
            {std::ofstream out(output/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
            std::ofstream(output/(name+".json"))<<audit.Json();
            std::printf("CLIFF-SILHOUETTE seed=%u pieces=%zu hard=%d\n",seed,audit.pieces.size(),audit.HardErrors());
        }
    }

    void LegacyWaterControls()
    {
        const bool baseline=std::getenv("RMG_RELIEF_BASELINE")!=nullptr;
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto output=root/"MapGenerator/Release/LowReliefLegacyWaterQA"/(baseline?"Water-before":"Water-after");
        std::filesystem::create_directories(output);int riverMajorityMaps=0,lowMaps=0;
        if(!baseline)for(const auto& file:std::filesystem::directory_iterator(root/"MapGenerator/Tests/Fixtures/ReliefRiver")) {
            if(file.path().extension()!=".state")continue;
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);
            auto cfg=Config(42,0,0,100);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            Check(map->GenerateMapBody(cfg),"frozen river confluence negative control initializes");LoadRampAttrs(*map);
            Check(ReplayConnectionState(*map,file.path(),true,true)>0,"the whole-map checker still rejects each immutable original network overlap");
            if(file.path().stem().string().find("Live-")==0)
                Check(ReplayConnectionState(*map,file.path())==0,"every frozen unsupported cliff chain repairs through the complete rule checker");
        }
        for(uint32_t seed:{5u,42u,7319u,20261028u,99241622u,37684046u})for(int density:{25,49,60,81,100}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);
            auto cfg=Config(seed,0,0,density);cfg.landType=RmLandType::Inland;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            cfg.slopeDensity=0;cfg.connectivity=0;cfg.withTechBuildings=false;
            Check(map->GenerateMapBody(cfg),"river network sample initializes");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();
            const int plannedWet=map->CountInlandWetCells();
            const int riverWet=static_cast<int>(std::count(map->riverChannelMask_.begin(),map->riverChannelMask_.end(),1));
            map->PrepareWaterShores();map->InitRegions();map->MakeRegions();map->RecalculateCellAttributes();map->EnsureShoreBeach();
            const auto wet=[&](const MapCell*c) { return map->IsRiverFallWater(c); };
            const int side=map->size_.workSide;std::vector<uint8_t> seen(static_cast<size_t>(side)*side,0);
            int count=0,largest=0,components=0;double l=1000,t=1000,r=-1000,b=-1000;
            ForCells(*map,[&](MapCell*c,int x,int y) {
                if(!wet(c))return;++count;const double u=(x-y+100-1)*.5,v=(x+y-100-1)*.5;
                l=(std::min)(l,u);r=(std::max)(r,u);t=(std::min)(t,v);b=(std::max)(b,v);
                if(seen[x+side*y])return;++components;
                std::vector<std::pair<int,int>> pending{{x,y}};seen[x+side*y]=1;
                for(size_t i=0;i<pending.size();++i)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
                    if(!dx && !dy)continue;const int xx=pending[i].first+dx,yy=pending[i].second+dy;
                    if(!wet(map->GetCellAt(xx,yy)) || seen[xx+side*yy])continue;
                    seen[xx+side*yy]=1;pending.emplace_back(xx,yy);
                }
                largest=(std::max)(largest,static_cast<int>(pending.size()));
            });
            const auto audit=map->AuditTerrainConnections();const auto name=std::to_string(seed)+"-w"+std::to_string(density);
            if(audit.HardErrors()) {
                const auto fixtures=root/"MapGenerator/Tests/Fixtures/ReliefRiver";std::filesystem::create_directories(fixtures);
                if(!std::filesystem::exists(fixtures/(name+".state")))WriteConnectionState(*map,fixtures/(name+".state"));
            }
            {std::ofstream out(output/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
            std::ofstream(output/(name+"-audit.json"))<<audit.Json();
            std::ofstream(output/(name+".json"))<<"{\"seed\":"<<seed<<",\"density\":"<<density<<",\"rivers\":"<<map->plannedRiverPaths_<<",\"lakes\":"<<map->plannedLakes_<<",\"wet\":"<<count<<",\"components\":"<<components<<",\"largest\":"<<largest<<",\"hard_errors\":"<<audit.HardErrors()<<"}\n";
            std::printf("LEGACY-WATER seed=%u density=%d paths=%d lakes=%d wet=%d components=%d largest=%d span=%.1f/%.1f hard=%d\n",seed,density,map->plannedRiverPaths_,map->plannedLakes_,count,components,largest,r-l,b-t,audit.HardErrors());
            if(!baseline) {
                Check(audit.HardErrors()==0 && IncompleteStructuralImages(*map)==0,"all river confluences retain complete valid shoreline geometry");
                Check(count>0 && map->plannedRiverPaths_>0,"nonzero water produces rivers instead of filling its quota with lakes");
                if(density<70){++lowMaps;riverMajorityMaps+=riverWet*2>plannedWet;}
            }
        }
        if(!baseline)Check(riverMajorityMaps*5>=lowMaps*4,"rivers supply most of the low and middle water budgets across the seed ensemble");
        std::printf("LOW-WATER-RIVERS maps=%d river-majority=%d\n",lowMaps,riverMajorityMaps);
    }

    void NaturalReliefControls()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const bool baseline=std::getenv("RMG_RELIEF_BASELINE")!=nullptr;
        const auto output=root/"MapGenerator/Release/LowReliefLegacyWaterQA"/(baseline?"Before":"After");
        std::filesystem::create_directories(output);
        for(uint32_t seed:{5u,42u,7319u}) {
            double previousGradient=0,quarterRate=0;int halfSlopes=0;
            for(int density:{0,10,25,50,75,100}) {
                auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,seed);LoadTheaterFixture(*map,0);
                map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();map->decorativeTerrain_.clear();
                map->globalOptions_.ruggedness=60;map->globalOptions_.cliffDensity=0;map->config_.slopeDensity=density;map->baseLevel_=4;
                ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=4;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=map->WorkAt(x,y).Byte(71)=0;});
                const auto random=map->RNG();map->GenerateOrganicHills();
                double sum=0,square=0;int count=0,slopes=0,steeps=0,lowest=12,highest=0,raised=0,lowered=0,highRelief=0;
                std::map<std::pair<int,int>,std::pair<double,int>> blocks;
                ForCells(*map,[&](MapCell*c,int x,int y) {
                    const int s=c->SlopeIndex;double height=c->Level;
                    for(int k=0;k<4;++k)height+=MapGenHills::Corners[s][k]*.25;
                    sum+=height;square+=height*height;++count;slopes+=s>0;steeps+=s>=13 && s<=16;
                    lowest=(std::min)(lowest,c->Level);highest=(std::max)(highest,CornerHeight(c,0));
                    for(int k=1;k<4;++k)highest=(std::max)(highest,CornerHeight(c,k));raised+=height>4;lowered+=height<4;
                    highRelief+=std::any_of(MapGenHills::Corners[s],MapGenHills::Corners[s]+4,[&](int z){return std::abs(c->Level+z-4)>=3;});
                    auto& block=blocks[{x/8,y/8}];block.first+=height;++block.second;
                });
                const double variance=square/count-(sum/count)*(sum/count);
                double gradientSquare=0;int edges=0;
                const auto surfaceHeight=[](const MapCell*c) {double z=c->Level;for(int k=0;k<4;++k)z+=MapGenHills::Corners[c->SlopeIndex][k]*.25;return z;};
                ForCells(*map,[&](MapCell*c,int x,int y){for(const auto d:{std::pair<int,int>{1,0},{0,1}})if(const auto* n=map->GetCellAt(x+d.first,y+d.second)){gradientSquare+=std::pow(surfaceHeight(c)-surfaceHeight(n),2);++edges;}});
                const double gradient=std::sqrt(gradientSquare/(std::max)(1,edges)),rate=gradient/std::sqrt((std::max)(.0001,variance));
                double blockSum=0,blockSquare=0;int blockCount=0;
                for(const auto& entry:blocks)if(entry.second.second>=32){const double h=entry.second.first/entry.second.second;++blockCount;blockSum+=h;blockSquare+=h*h;}
                const double macroVariance=blockSquare/(std::max)(1,blockCount)-std::pow(blockSum/(std::max)(1,blockCount),2);
                const auto audit=map->AuditTerrainConnections();auto actual=map->RNG(),expected=random;
                Check(audit.HardErrors()==0 && actual.Next()==expected.Next(),"relief controls retain actual TMP vertices and deterministic random streams");
                const auto name=std::to_string(seed)+"-d"+std::to_string(density);
                {std::ofstream out(output/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
                std::ofstream(output/(name+".json"))<<"{\"density\":"<<density<<",\"cells\":"<<count<<",\"slopes\":"<<slopes<<",\"steep\":"<<steeps<<",\"lowest\":"<<lowest<<",\"highest\":"<<highest<<",\"raised\":"<<raised<<",\"lowered\":"<<lowered<<",\"high_relief\":"<<highRelief<<",\"variance\":"<<variance<<",\"macro_variance\":"<<macroVariance<<",\"gradient\":"<<gradient<<",\"normalized_rate\":"<<rate<<",\"hard_errors\":"<<audit.HardErrors()<<"}\n";
                std::printf("NATURAL-RELIEF seed=%u density=%d slopes=%d/%d steep=%d range=%d-%d raised=%d high=%d variance=%.4f macro=%.4f rate=%.4f hard=%d\n",seed,density,slopes,count,steeps,lowest,highest,raised,highRelief,variance,macroVariance,rate,audit.HardErrors());
                if(!baseline) {
                    if(density==0)Check(slopes==0 && highest==4 && lowest==4,"zero optional relief stays genuinely flat");
                    else if(density>=50)Check(gradient>=previousGradient*.85,"higher settings retain at least the previous height-change rate");
                    if(density==10 || density==25)Check(lowest>=1 && lowest<4 && highest>4 && highest<=7 && highRelief<count*.01,"low settings retain broad genuine hills and hollows around the original datum");
                    if(density==100) {
                        Check(lowest>=0 && lowest<=2 && highest>=6 && highest<=8 && macroVariance>=.15,"maximum ordinary relief varies on both sides of its original datum with bounded larger peaks and hollows");
                        Check(rate>quarterRate*1.6,"the control increases height variation speed independently of its amplitude");
                        Check(highRelief>0 && highRelief<count*.10,"maximum relief keeps at least ninety percent of ground within minus two through plus two of its original datum");
                        Check(raised>count*.15 && lowered>count*.15,"ordinary relief includes substantial real raised and lowered ground");
                        Check(slopes>count*.15 && slopes>halfSlopes,"maximum relief increases connected slope coverage through real surface height variation");
                    }
                }
                if(density==50)halfSlopes=slopes;
                if(density==25)quarterRate=rate;
                previousGradient=gradient;
            }
        }
    }

    void SlopeDensityControls()
    {
        const auto hills = [&](int percent) {
            auto map=std::make_unique<RandomMapGenerator>();
            Prepare(*map,42); LoadTheaterFixture(*map,0);
            map->globalOptions_.ruggedness=60;
            map->config_.slopeDensity=75;
            map->config_.terrainWavePercent=percent;
            map->GenerateOrganicHills();
            std::vector<std::pair<int,int>> surface;
            ForCells(*map,[&](const MapCell* c,int,int) { surface.emplace_back(c->Level,c->SlopeIndex); });
            return surface;
        };
        const auto base=hills(0);
        Check(std::any_of(base.begin(),base.end(),[](auto c){return c.second!=0;}) && base==hills(100),
            "terrain wave leaves every organic hill height and slope unchanged on the same input floor");
        int totals[5]={},steeps[5]={};const int densities[5]={0,25,50,75,100};
        for(uint32_t seed:{5u,42u,7319u}) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,seed);LoadTheaterFixture(*map,0);
            map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();map->decorativeTerrain_.clear();
            map->globalOptions_.ruggedness=60;map->baseLevel_=4;
            for(int i=0;i<5;++i) {
                map->config_.slopeDensity=densities[i];map->hillFlatLevels_.clear();map->startHillFlats_.clear();
                ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=4;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=0;});
                const auto rng=map->RNG();map->GenerateOrganicHills();
                ForCells(*map,[&](MapCell*c,int,int){totals[i]+=c->SlopeIndex>0;steeps[i]+=c->SlopeIndex>=13 && c->SlopeIndex<=16;});
                auto actual=map->RNG(),expected=rng;Check(actual.Next()==expected.Next(),"all slope density values preserve the terrain RNG");
                Check(map->AuditTerrainConnections().HardErrors()==0,"each slope density passes the complete shared-vertex and actual TMP checks");
            }
        }
        for(int i=0;i<5;++i)std::printf("SLOPE-DENSITY value=%d slopes=%d steep=%d fraction=%.5f\n",densities[i],totals[i],steeps[i],steeps[i]/double((std::max)(1,totals[i])));
        Check(totals[0]==0,"zero slope density produces no optional hills on free ground");
        for(int i=1;i<5;++i)Check(totals[i]>=totals[i-1],"optional slope coverage rises monotonically across the control range");
        Check(totals[4]>=totals[2]*1.35,"maximum relief has substantially more connected slopes than the middle setting");
        Check(steeps[2]>=totals[2]*.04 && steeps[2]<=totals[2]*.06,"density fifty produces approximately five percent steep diagonal slopes");
        Check(steeps[4]>=totals[4]*.10 && steeps[4]<=totals[4]*.15,"density one hundred produces ten to fifteen percent steep diagonal slopes");
        for(const auto pair:std::vector<std::pair<int,double>>{{0,0},{25,15},{50,30},{75,65},{100,100}})
            Check(std::abs(MapGenControls::Vegetation(pair.first)-pair.second)<.00001,"displayed vegetation maps to the requested floating-point internal density");
    }

    void WideContourCounterexamples()
    {
        for(const auto item:std::vector<std::pair<uint32_t,int>>{{1u,6},{2026u,2},{987654u,137}}) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,item.first);LoadTheaterFixture(*map,0);
            const auto input=std::filesystem::path("MapGenerator/Tests/Fixtures/WideContours")/(std::to_string(item.first)+"-regions.state");
            ReplayConnectionState(*map,input,true,true);
            const int unreachable=UnreachablePlateauCells(*map);
            Check(unreachable==item.second,"each immutable wide-contour failure still exposes its disconnected ground cells");
            std::printf("WIDE-COUNTEREXAMPLE seed=%u inaccessible=%d\n",item.first,unreachable);
        }
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(1609012998u,0,100,60);
        cfg.overrideMapWidth=cfg.overrideMapHeight=100;LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen wide-path height-edge failure initializes");LoadRampAttrs(*map);
        const int hard=ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/WideContours/826467046-1609012998.state",true,true);
        Check(hard==6,"the unchanged complete-map checker rejects all six naked height edges in the frozen wide contour failure");
        std::printf("WIDE-COUNTEREXAMPLE seed=826467046 hard=%d\n",hard);
        const auto before=map->CaptureTerrainConnections();map->RepairWaterfallCliffSides();
        const auto after=map->CaptureTerrainConnections();const int repaired=MapGenConnections::Check(after).HardErrors();int changed=0;
        for(const auto&e:before.cells) {
            const auto& n=after.cells.at(e.first);
            Check(std::tie(e.second.tile,e.second.sub,e.second.ramp)==std::tie(n.tile,n.sub,n.ramp),"frozen waterfall-plane repair preserves every actual terrain image and slope");
            if(e.second.level!=n.level){++changed;Check(e.second.waterfallPlane && !before.shapes.count(e.second.tile),"only explicitly marked plain waterfall-apron cells change level");}
        }
        Check(repaired==0 && changed>0 && changed<=32,"the exact original naked height edges close through audited flat-surface plane propagation");
        std::printf("WIDE-COUNTEREXAMPLE repaired=%d changed=%d\n",repaired,changed);

    }

    #include "WaterCliffTests.inl"
    #include "WaterfallFootTests.inl"
    #include "WaterfallPortTests.inl"
    #include "RiverFallChainTests.inl"
    #include "RiverFallBridgeTests.inl"
    #include "CoastalFeedbackTests.inl"
    #include "CoastalBackshoreTests.inl"
    #include "CoastalArtifactFeedbackTests.inl"
    #include "RaisedCliffPocketTests.inl"
    #include "ReliefShapeTests.inl"
    #include "ReliefDecorationTests.inl"
    #include "WaterGroundResidueTests.inl"
    #include "DirectionIslandTests.inl"
    #include "CliffLayerFeedbackTests.inl"
    #include "BackfaceWalkTests.inl"
    #include "ShoreCliffPolishTests.inl"
    #include "BridgeOpportunityTests.inl"
    #include "DirectionStyleTests.inl"
    #include "NativeDirectionDiversityTests.inl"
    #include "WadingFeedbackTests.inl"
    #include "NativeStripCompactionTests.inl"
    #include "ShoreArtifactFeedbackTests.inl"
    #include "DirectionReviewTests.inl"
    #include "CoastalPerformanceTests.inl"
    #include "IslandSlopeBalanceTests.inl"
    #include "AuditStorageTests.inl"
    #include "SharedResourceRefitTests.inl"
    #include "OrdinarySlopeWaterTests.inl"
    #include "NaturalCliffPreview.inl"

    int LoadWoodBridgeReference(RandomMapGenerator& map)
    {
        Prepare(map,317);LoadTheaterFixture(map,0);
        map.terrainObjects_.clear();map.structures_.clear();map.startingPoints_.clear();map.config_.connectivity=100;map.baseLevel_=0;
        ForCells(map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=0;c->OverlayTypeIndex=-1;c->AltFlags=0;map.WorkAt(x,y).Byte(69)=0;});
        std::ifstream input("MapGenerator/Tests/Fixtures/WoodBridges/reference.txt");int x,y,t,sub,z;
        while(input>>x>>y>>t>>sub>>z) {
            auto*c=map.GetCellAt(x,y);Check(c!=nullptr,"wood bridge reference remains inside its original map");if(!c)continue;
            c->IsoTileTypeIndex=t;c->Height=static_cast<uint8_t>(sub);c->Level=z;
            const auto*f=map.TileCellAttrAt(t,sub);c->SlopeIndex=f?f->rampType:0;
        }
        std::ifstream overlays("MapGenerator/Tests/Fixtures/WoodBridges/overlays.txt");int type,data,count=0;
        while(overlays>>x>>y>>type>>data){auto*c=map.GetCellAt(x,y);c->OverlayTypeIndex=type;c->OverlayData=static_cast<uint8_t>(data);++count;}
        return count;
    }

    void WoodBridgeReference()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        const int count = LoadWoodBridgeReference(*map);
        const auto good=map->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(good);
        std::ofstream("MapGenerator/Release/TrailCliffWoodBridgeQA/wood-reference.json")<<audit.Json();
        Check(count==58 && audit.HardErrors()==0,"both original maximal wood spans and all native cliff connections pass the whole-map checker");
        for(const auto at:{std::pair<int,int>{100,73},{100,74},{100,75},{130,82},{131,82},{132,82}}) {
            auto broken=good;broken.cells.at(at).ramp=1;
            Check(MapGenConnections::Check(broken).Count("wood_bridge_clearance")>0,"every one of the three bridge lanes rejects slopes");
            broken=good;++broken.cells.at(at).level;
            Check(MapGenConnections::Check(broken).Count("wood_bridge_clearance")>0,"every one of the three bridge lanes rejects a local height change");
        }
        auto broken=good;broken.cells.at({100,74}).overlay=-1;
        Check(MapGenConnections::Check(broken).Count("wood_bridge_head")>0,"an interrupted overlay span cannot pass with correct terrain alone");
        broken=good;broken.cells.at({115,74}).overlay=237;
        Check(MapGenConnections::Check(broken).Count("wood_bridge_span")>0,"an elevated span cannot exceed the user's measured twenty-nine overlay cells");
        broken=good;++broken.cells.at({100,74}).overlayData;
        Check(MapGenConnections::Check(broken).Count("wood_bridge_overlay")>0,"overlay frames retain the measured bridge orientation");
        const auto random=map->RNG();map->config_.slopeDensity=100;map->GenerateOrganicHills();
        const int datumShift = map->baseLevel_ - good.baseLevel;
        ForCells(*map, [&](MapCell* c, int xx, int yy) {
            if (map->IsHighWoodBridgeClearance(xx, yy))
                Check(c->Level == good.cells.at({xx, yy}).level + datumShift && !c->SlopeIndex,
                    "maximum hill relief preserves all three lanes below elevated bridges");
        });
        auto actual=map->RNG(),expected=random;Check(actual.Next()==expected.Next(),"bridge protection preserves the main random stream");
        // Restore the exact original layout, replacing just the two pairs of
        // heads by ordinary straight cliff chains. Generation must discover
        // these crossings without moving or reshaping their plateaux.
        const auto reset=[&]() {
            map->baseLevel_ = good.baseLevel;
            map->placedBridges_.clear();map->hillFlatLevels_.clear();map->decorativeTerrain_.clear();
            map->structures_.clear();map->terrainObjects_.clear();
            for(const auto&e:good.cells){auto*c=map->GetCellAt(e.first.first,e.first.second);c->IsoTileTypeIndex=e.second.tile;c->Height=static_cast<uint8_t>(e.second.sub);c->Level=e.second.level;c->SlopeIndex=e.second.ramp;c->OverlayTypeIndex=-1;c->AltFlags=0;}
            for(const auto h:std::vector<std::array<int,4>>{{84,72,1,18},{115,72,3,38},{129,65,4,8},{129,96,6,26}}) {
                const auto*a=map->TileCellAttrAt(map->woodBridgeSetIndex_+h[2]-1,0);
                for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx){auto*c=map->GetCellAt(h[0]+xx,h[1]+yy);c->IsoTileTypeIndex=0;c->Height=0;c->Level=0;}
                for(int u=0;u<5;++u)map->PlaceWaterDetailTile(map->shoreTileIndex_+h[3]-1,
                    (h[0]+(h[2]==3?1:0)+(h[2]>=4?u:0)) | ((h[1]+(h[2]==6?1:0)+(h[2]<4?u:0))<<16),0,4);
            }
        };
        reset();const auto before=Fingerprint(*map);map->config_.connectivity=0;map->PlaceHighWoodBridges();
        Check(Fingerprint(*map)==before && map->placedBridges_.empty(),"zero connectivity places no elevated wood bridge");
        for(int density:{25,50}) {
            reset();map->config_.connectivity=density;map->PlaceHighWoodBridges();
            Check(map->placedBridges_.size()<=1,"lower connectivity thins wood bridges and increases their shared spacing");
        }
        reset();
        map->config_.connectivity=100;map->PlaceHighWoodBridges();int heads=0;
        ForCells(*map,[&](MapCell*c,int,int){heads+=c->IsoTileTypeIndex>=map->woodBridgeSetIndex_ && c->IsoTileTypeIndex<map->woodBridgeSetIndex_+6 && c->Height==0;});
        const auto after=map->AuditTerrainConnections();std::ofstream("MapGenerator/Release/TrailCliffWoodBridgeQA/wood-generated.json")<<after.Json();
        Check(heads==4 && map->placedBridges_.size()==2 && after.HardErrors()==0,"both orientations are discovered between existing cliffs at the user's maximum span");
        Check(map->structures_.size()==4,"each generated high wood bridge has exactly two repair huts");
        for(const auto& hut:map->structures_) {
            std::ifstream taught("MapGenerator/Tests/Fixtures/TrailRhythmBridgeCliff/huts.txt");int hx,hy;bool measured=false;
            while(taught>>hx>>hy)measured|=hut.coords.X==hx && hut.coords.Y==hy;
            Check(measured && hut.purpose==MapStructurePurpose::BridgeRepair && hut.ShouldExport(false),"every elevated hut occupies a taught effective cell and exports with technology disabled");
            const auto*c=map->GetCellAt(hut.coords.X,hut.coords.Y);
            Check(c && c->Level==4 && !c->SlopeIndex && !map->IsWaterTile(c) && !map->IsDirtRoadTile(c),"elevated huts stand on dry flat upper ground outside the approach lane");
        }
        for(const auto pair:std::vector<std::array<int,4>>{{83,117,74,0},{64,98,131,1}}) {
            int left=0,right=0;
            for(const auto& hut:map->structures_) {
                const int along=pair[3]?hut.coords.Y:hut.coords.X,across=pair[3]?hut.coords.X:hut.coords.Y;
                if(along==pair[0])left=across-pair[2];if(along==pair[1])right=across-pair[2];
            }
            Check(left*right<0,"the two elevated huts prefer opposite corresponding shoulders");
        }
        std::printf("WOOD-BRIDGE-REFERENCE overlays=%d reference-hard=%d generated-heads=%d bridges=%zu hard=%d\n",count,audit.HardErrors(),heads,map->placedBridges_.size(),after.HardErrors());
        reset();map->config_.connectivity=100;
        // Keep the dry front's required apron. The opposite head still
        // overlaps complete two-by-two water art at the end of the span.
        for(int yy=72;yy<=76;yy+=2)for(int xx=88;xx<=114;xx+=2)
            map->PlaceWaterDetailTile(map->waterTileIndex_,xx|(yy<<16),0,4);
        WriteConnectionState(*map,"MapGenerator/Release/LocalTrailDetailQA/wood-water-before.state");
        map->PlaceHighWoodBridges();int overWater=0;
        ForCells(*map,[&](MapCell*c,int,int){overWater+=MapGenWoodBridges::Overlay(c->OverlayTypeIndex) && map->IsWaterTile(c);});
        const auto waterAudit=map->AuditTerrainConnections();
        WriteConnectionState(*map,"MapGenerator/Release/LocalTrailDetailQA/wood-water.state");
        std::ofstream("MapGenerator/Release/LocalTrailDetailQA/wood-water.json")<<waterAudit.Json();
        Check(overWater>=20 && waterAudit.HardErrors()==0,"wood bridge heads can meet complete multi-cell water images without leaving fragments");
        std::printf("WOOD-WATER overlay-on-water=%d hard=%d\n",overWater,waterAudit.HardErrors());
    }

    void WoodBridgeNaturalMaps()
    {
        const auto directory=std::filesystem::path("MapGenerator/Release/LocalTrailDetailQA/WoodMaps");std::filesystem::create_directories(directory);
        int mapsWithBridges=0;
        for(uint32_t seed:{73u,913u,7319u}) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(seed,0,100,0);
            cfg.landType=RmLandType::Mountainous;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=100;cfg.oreDensity=0;cfg.withTechBuildings=false;cfg.SetEditorControls(50,30,false);
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"natural elevated wood bridge sample initializes");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();
            char prior[32]={};GetEnvironmentVariableA("RMG_NOBRIDGE",prior,sizeof(prior));SetEnvironmentVariableA("RMG_NOBRIDGE","1");map->MakeRegions();SetEnvironmentVariableA("RMG_NOBRIDGE",prior[0]?prior:nullptr);
            WriteConnectionState(*map,directory/(std::to_string(seed)+"-before.state"));
            std::vector<std::pair<MapCell*,MapCell>> originalCells;ForCells(*map,[&](MapCell*c,int,int){originalCells.emplace_back(c,*c);});
            const auto random=map->RNG();map->PlaceHighWoodBridges(true);auto actual=map->RNG(),expected=random;
            Check(actual.Next()==expected.Next(),"natural elevated bridge selection preserves the main random stream");
            struct Span {int x,y,dx,dy,length;};std::vector<Span> spans;
            ForCells(*map,[&](MapCell*c,int x,int y){if(c->Height)return;
                for(const auto& h:MapGenWoodBridges::Heads)if(h.dx+h.dy==1 && c->IsoTileTypeIndex==map->woodBridgeSetIndex_+h.slot-1) {
                    int length=0;while(const auto*n=map->GetCellAt(x+2+h.dx*length,y+2+h.dy*length)) {
                        if(!MapGenWoodBridges::Overlay(n->OverlayTypeIndex))break;++length;
                    }
                    spans.push_back({x+h.entryX-h.dy,y+h.entryY-h.dx,h.dx,h.dy,length+5});
                }});
            std::vector<std::pair<MapCell*,MapCell>> selected;ForCells(*map,[&](MapCell*c,int,int){selected.emplace_back(c,*c);});
            for(const auto& c:originalCells)*c.first=c.second;
            for(const auto& s:spans)Check(MapGenWoodBridges::SavesTravel(map->BridgeLandDistance(s.x,s.y,s.dx,s.dy,s.length),s.length),"every natural elevated bridge independently saves thirty cells or connects the originally separate banks");
            for(const auto& c:selected)*c.first=c.second;
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            const auto audit=map->AuditTerrainConnections();int overlays=0;
            ForCells(*map,[&](MapCell*c,int,int){overlays+=MapGenWoodBridges::Overlay(c->OverlayTypeIndex);});mapsWithBridges+=overlays>0;
            const auto name=std::to_string(seed);WriteConnectionState(*map,directory/(name+".state"));std::ofstream(directory/(name+".json"))<<audit.Json();
            std::ofstream dump(directory/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
            Check(audit.HardErrors()==0,"natural bridge maps retain complete heads, actual cliff ports and three flat lanes after every generation stage");
            ForCells(*map,[&](MapCell*c,int x,int y){if(c->Height)return;for(const auto& h:MapGenWoodBridges::Heads)
                if(c->IsoTileTypeIndex==map->woodBridgeSetIndex_+h.slot-1) {
                    bool road=false;for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)
                        road|=map->IsDirtRoadTile(map->GetCellAt(x+h.entryX+xx,y+h.entryY+yy));
                    Check(road,"every generated elevated bridge retains a road at each upper landing");
                }});
            std::printf("WOOD-BRIDGE-MAP seed=%u overlay-cells=%d bridges=%zu hard=%d\n",seed,overlays,map->placedBridges_.size(),audit.HardErrors());
        }
        std::printf("WOOD-NATURAL-TRAVEL maps-with-useful-bridges=%d/3\n",mapsWithBridges);
    }

    void WoodBridgeTerminalReplay()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(73);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen wood bridge terminal counterexample initializes");LoadRampAttrs(*map);
        const auto path=std::filesystem::path("MapGenerator/Tests/Fixtures/WoodBridges/73-terminals-rejected.state");
        Check(ReplayConnectionState(*map,path,true,true)==4,"the immutable original bridge candidate still exposes its four mismatched cliff terminals");
        const auto before=map->CaptureTerrainConnections();const auto result=map->RepairTerrainConnections(96,6,MapGenConnections::RepairScope::Cliffs);
        Check(result.after.HardErrors()==0,"the exact frozen terminal layout closes through complete native cliff transactions");
        ForCells(*map,[&](MapCell*c,int x,int y){if(map->IsHighWoodBridgeClearance(x,y))Check(c->Level==before.cells.at({x,y}).level && !c->SlopeIndex,"terminal repair preserves the three original bridge clearance lanes");});
    }

    void WoodBridgeWaterMaps()
    {
        using namespace MapGenConnections;
        const auto out=std::filesystem::path("MapGenerator/Release/LocalTrailDetailQA/WaterMaps");std::filesystem::create_directories(out);
        int crossings=0;
        for(uint32_t seed:{31001u,31002u}) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(seed,0,100,60);
            cfg.landType=RmLandType::Mountainous;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=100;cfg.oreDensity=0;cfg.withTechBuildings=false;cfg.SetEditorControls(50,30,false);
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"water bridge regression field initializes");LoadRampAttrs(*map);
            map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();map->baseLevel_=0;
            // Deliberately provide compatible opposing cliffs and a narrow
            // river. Random maps need not contain a legal crossing within
            // the user's maximum span, so occurrence is tested separately.
            ForCells(*map,[&](MapCell*c,int x,int y){
                const int axis=seed==31001u?x-100:y-150;
                c->IsoTileTypeIndex=std::abs(axis)<=3?map->waterTileIndex_+8:0;c->Height=c->SlopeIndex=0;
                c->Level=std::abs(axis)>=12?4:0;c->OverlayTypeIndex=-1;c->AltFlags=0;
                map->WorkAt(x,y).Byte(69)=0;map->WorkAt(x,y).data[14]=std::abs(axis)<=3?7:0;
            });
            Check(map->BuildWaterShore(7,0,true),"the narrow river receives complete native shore images");map->PrepareWaterShores();
            map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->ResolveTerrainSeams();map->RepairTerrainConnections();
            Check(map->AuditTerrainConnections().HardErrors()==0,"both opposing cliff chains and the river are legal before bridge placement");
            WriteConnectionState(*map,out/(std::to_string(seed)+"-before.state"));
            if(seed==31002u)Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/LocalTrailDetail/31002-before-water-bridge.state",true,true)==0,"the exact frozen five-cell-head rejection is replayed before repair");
            map->PlaceHighWoodBridges(true);
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            const auto audit=map->AuditTerrainConnections();int water=0,wood=0;
            ForCells(*map,[&](MapCell*c,int,int){if(MapGenWoodBridges::Overlay(c->OverlayTypeIndex)){++wood;water+=map->IsWaterTile(c);}});
            const auto name=std::to_string(seed);WriteConnectionState(*map,out/(name+".state"));std::ofstream(out/(name+".json"))<<audit.Json();
            std::ofstream dump(out/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
            Check(audit.HardErrors()==0,"all final coast, cliff, road and three-lane bridge constraints pass together");
            const auto scene = map->CaptureTerrainConnections();
            auto blocked = map->OccupiedLandCells(scene);
            for (const auto& entry : scene.cells) {
                const auto& at = entry.first;
                const auto shape = scene.shapes.find(entry.second.tile);
                if ((shape != scene.shapes.end() && (shape->second.kind == Kind::WoodBridge || shape->second.kind == Kind::WaterBridge))
                    || (entry.second.overlay >= 74 && entry.second.overlay <= 101)
                    || map->IsHighWoodBridgeClearance(at.first, at.second)) blocked.insert(at);
            }
            ForCells(*map,[&](MapCell*c,int x,int y){if(c->Height)return;for(const auto& h:MapGenWoodBridges::Heads)
                if(c->IsoTileTypeIndex==map->woodBridgeSetIndex_+h.slot-1) {
                    bool road=false;for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)road|=map->IsDirtRoadTile(map->GetCellAt(x+h.entryX+xx,y+h.entryY+yy));
                    Check(road,"water-crossing wood bridges retain roads at both ends");
                    const XY landing{x + h.entryX, y + h.entryY};
                    const auto reachable = LandRouteParents(scene, landing, blocked);
                    int depth = 0;
                    for (const auto& entry : reachable) {
                        const int dx = entry.first.first - landing.first;
                        const int dy = entry.first.second - landing.second;
                        const auto& cell = scene.cells.at(entry.first);
                        if (std::abs(dx * h.dy + dy * h.dx) <= 12 && cell.level >= scene.cells.at(landing).level)
                            depth = (std::max)(depth, -dx * h.dx - dy * h.dy);
                    }
                    Check(depth >= 12, "each head reaches its own inland cliff-top bank without any bridge deck");
                    std::printf("WOOD-WATER-BANK seed=%u landing=%d,%d height=%d dry-depth=%d\n",
                        seed, landing.first, landing.second, scene.cells.at(landing).level, depth);
                }});
            std::printf("WOOD-WATER-MAP seed=%u wood=%d water=%d hard=%d\n",seed,wood,water,audit.HardErrors());
            crossings+=water>0;if(crossings>=2)break;
        }
        Check(crossings==2,"both wood bridge orientations cross actual water with roads after the complete remaining pipeline");
    }

    void WoodBridgeLandingReplay()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(73,0,100,0);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=100;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen bridge landing sample initializes");LoadRampAttrs(*map);
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/LocalTrailDetail/73-lost-landing.state",true,true)==0,"the frozen missing-road example has otherwise legal terrain");
        int missing=0;
        ForCells(*map,[&](MapCell*c,int x,int y){if(c->Height)return;for(const auto& h:MapGenWoodBridges::Heads)
            if(c->IsoTileTypeIndex==map->woodBridgeSetIndex_+h.slot-1) {
                bool road=false;for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)road|=map->IsDirtRoadTile(map->GetCellAt(x+h.entryX+xx,y+h.entryY+yy));
                missing+=!road;
            }});
        Check(missing==1,"the unchanged original layout still exposes its one lost bridge approach");
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/LocalTrailDetail/73-before-bridge.state",true,true)==0,"the unchanged pre-bridge field remains a legal input");
        const int detour=map->BridgeLandDistance(122,161,1,0,9);
        Check(!MapGenWoodBridges::SavesTravel(detour,9),"the old displayed span fails the complete travel preflight on the exact frozen field");
        map->PlaceHighWoodBridges(true);
        Check(map->placedBridges_.empty() && map->AuditTerrainConnections().HardErrors()==0,"the exact frozen field now rejects its uneconomical elevated bridge without changing valid terrain");
        map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
        ForCells(*map,[&](MapCell*c,int x,int y){if(c->Height)return;for(const auto& h:MapGenWoodBridges::Heads)
            if(c->IsoTileTypeIndex==map->woodBridgeSetIndex_+h.slot-1) {
                bool road=false;for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx)road|=map->IsDirtRoadTile(map->GetCellAt(x+h.entryX+xx,y+h.entryY+yy));
                Check(road,"the frozen bridge input retains both landing roads through the whole pipeline");
            }});
        Check(map->AuditTerrainConnections().HardErrors()==0,"the entire frozen landing replay passes all terrain and road rules");
        WriteConnectionState(*map,"MapGenerator/Release/LocalTrailDetailQA/landing-replay.state");
        std::printf("WOOD-LANDING-REPLAY bridges=%zu\n",map->placedBridges_.size());
    }

    void LocalCliffMotifs()
    {
        int i=0;
        for(const auto& motif:MapGenContours::CliffDetailMotifs()) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(73);cfg.overrideMapWidth=77;cfg.overrideMapHeight=85;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"native local cliff motif initializes");LoadRampAttrs(*map);
            const auto path=std::filesystem::path("MapGenerator/Tests/Fixtures/LocalTrailDetail/CliffDetails")/(std::to_string(i)+".state");
            Check(ReplayConnectionState(*map,path,true,true)==0,"independently composed native cliff images form a complete compact structure");
            const auto audit=map->AuditTerrainConnections();int blocks=0;
            for(const auto& p:audit.pieces)if(p.x>=74 && p.x<=86 && p.y>=80 && p.y<80+motif.path.back().first)++blocks;
            Check(blocks>=4 && blocks<=8 && blocks==motif.tiles,"the actual deviation consists of four through eight complete cliff tiles");
            std::printf("CLIFF-DETAIL fixture=%d blocks=%d reach=%d hard=%d\n",i,blocks,motif.path.back().first,audit.HardErrors());++i;
        }
    }

    void AutonomousShoreOverlap()
    {
        const auto out=std::filesystem::path("MapGenerator/Release/LocalTrailDetailQA/RepairedShore");std::filesystem::create_directories(out);
        for(const std::string suffix:{"","-regions","-hills"}) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,60);cfg.overrideMapWidth=cfg.overrideMapHeight=80;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen overlapping coast initializes");LoadRampAttrs(*map);
            const auto name="1295658154-80x80"+suffix;
            const auto input=std::filesystem::path("MapGenerator/Tests/Fixtures/AutonomousTerrainQA")/(name+".state");
            Check(ReplayConnectionState(*map,input,true,true)==7,"the exact historical coast retains all seven ownership and connection defects");
            const int remaining=ReplayConnectionState(*map,input);
            if(suffix.empty()) {
                Check(remaining==7,"the late damaged image with an object lock is rejected without altering protected terrain");
                const auto rejected=out.parent_path()/"RejectedShore";std::filesystem::create_directories(rejected);WriteConnectionState(*map,rejected/(name+".state"));
            } else {
                Check(remaining==0 && IncompleteStructuralImages(*map)==0,"the original pre-decoration coast repairs as whole images through the unchanged hard constraints");
                WriteConnectionState(*map,out/(name+".state"));
            }
        }
    }

    void WoodBridgeWaterfallPorts()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(44359937,0,100,60);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen wood bridge beside a waterfall initializes");LoadRampAttrs(*map);
        std::ifstream input("MapGenerator/Tests/Fixtures/LocalTrailDetail/44359937-wood-waterfall.txt");int x,y,t,sub,z,ramp;
        while(input>>x>>y>>t>>sub>>z>>ramp) {
            auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=static_cast<uint8_t>(sub);c->Level=z;c->SlopeIndex=ramp;
        }
        Check(OpenWaterfallCliffPorts(*map)==0,"the independent waterfall matcher recognizes the existing wood-head cliff ports");
    }

    void HighwayBridgeAprons()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(42, 0, 0, 0);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.connectivity = 100;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "the highway apron fixture initializes");
        if (!map->TileCellHasFrame(map->pavedRoadsIndex_, 0)) {
            Check(false, "prepare the native paved fixtures with PrepareRoadFixtures.py --highways");
            return;
        }
        map->baseLevel_ = 0;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            const bool water = x >= 90 && x < 94;
            cell->IsoTileTypeIndex = water ? map->WaterFillTile() : 0;
            cell->Height = cell->SlopeIndex = 0;
            cell->Level = 0;
            cell->OverlayTypeIndex = -1;
            cell->AltFlags = 0;
            map->WorkAt(x,y) = WorkCell();
            map->WorkAt(x,y).data[14] = water ? 7 : 0;
        });
        Check(map->BuildWaterShore(7, 0, true), "the highway crosses a native river shoreline");
        map->EnsureShoreBeach();
        const auto coast = Fingerprint(*map);
        map->PlaceHighways();
        Check(Fingerprint(*map) == coast, "zero highway density leaves the terrain alone");
        map->config_.highwayDensity = 100;
        map->PlaceHighways();
        const auto scene = map->CaptureTerrainConnections();
        const auto banks = RoadBridgeLandings(scene);
        const auto paved = std::count_if(banks.begin(), banks.end(), [](const auto& bank) { return bank.paved; });
        Check(paved >= 2 && paved % 2 == 0 && static_cast<size_t>(paved) == banks.size(),
            "a highway builds its own paired concrete approaches before the wooden bridge pass");
        Check(CheckScene(scene).HardErrors() == 0, "the paving and the native shoreline both connect");
        auto broken = scene;
        for (const auto& bank : banks) if (bank.paved) {
            auto& cell = broken.cells.at({bank.x, bank.y});
            cell.tile = scene.beachTile;
            cell.sub = 0;
            break;
        }
        Check(CheckScene(broken).Count("highway_bridge_approach") > 0, "the checker detects a missing paved lane");
        map->EnsureShoreBeach();
        map->DecorateWaterTiles();
        const auto finished = map->CaptureTerrainConnections();
        Check(CheckScene(finished).HardErrors() == 0, "beach painting and water smoothing keep the highway connected");
        for (const auto& entry : scene.cells) if (MapGenBridgeTiles::PavedLow(entry.second.overlay)
            && entry.second.tile == map->WaterFillTile()) {
            const auto& cell = finished.cells.at(entry.first);
            Check(cell.tile != map->WaterFillTile() && cell.overlay == entry.second.overlay,
                "water under the concrete bridge uses the final art without changing the deck");
        }
    }

    void HighwayEndJunctions()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(42,0,0,0);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.highwayDensity = 100;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"the road junction fixture initializes");
        ForCells(*map,[&](MapCell* cell,int x,int y) {
            cell->IsoTileTypeIndex = 0;
            cell->Height = cell->SlopeIndex = cell->Level = 0;
            cell->OverlayTypeIndex = -1;
            cell->AltFlags = 0;
            map->WorkAt(x,y) = WorkCell();
        });
        const auto flat = map->CaptureTerrainConnections();
        const XY center{100,120};
        const int road = map->pavedRoadsIndex_, end = map->pavedRoadEndsIndex_;
        const auto pave = [&](Snapshot& scene,bool alongX,int first,int last) {
            for (int station = first; station <= last; ++station) {
                const int tile = station == first ? end+(alongX ? 2 : 1)
                    : station == last ? end+(alongX ? 0 : 3) : road+!alongX;
                const auto art = scene.roadShapes.find(tile);
                if (art == scene.roadShapes.end()) return false;
                const XY at = alongX ? XY{center.first+station,center.second-1} : XY{center.first-1,center.second+station};
                for (const auto& frame : art->second.frames)
                    scene.cells.at({at.first+frame.x,at.second+frame.y}) = {tile,frame.sub,0};
            }
            return true;
        };
        for (bool alongX : {true,false}) for (int sign : {-1,1}) {
            auto tee = flat;
            const bool forward = sign > 0;
            Check(pave(tee,!alongX,-14,14) && pave(tee,alongX,forward ? -12 : 2,forward ? -2 : 12),
                "the branch cap ends one cell before the through-road shoulder");
            map->ApplyTerrainConnectionChanges(tee);
            map->JoinHighwayApproaches();
            tee = map->CaptureTerrainConnections();
            const int teeSlot = alongX ? (forward ? 6 : 8) : (forward ? 7 : 5);
            Check(tee.cells.at(center).tile == road+teeSlot && CheckScene(tee).HardErrors() == 0,
                "an adjacent road cap becomes a valid tee in every orientation");

            Check(pave(tee,alongX,forward ? 2 : -12,forward ? 12 : -2),"the opposite cap approaches the tee");
            map->ApplyTerrainConnectionChanges(tee);
            map->JoinHighwayApproaches();
            const auto cross = map->CaptureTerrainConnections();
            const int crossingSlot = cross.cells.at(center).tile-road;
            Check(crossingSlot >= 2 && crossingSlot <= 4 && CheckScene(cross).HardErrors() == 0,
                "the second branch upgrades the tee to a complete four-way junction");
        }
        for (bool alongX : {true,false}) {
            auto gap = flat;
            Check(pave(gap,alongX,-22,-8) && pave(gap,alongX,8,22),"two existing highways face each other across a gap");
            map->ApplyTerrainConnectionChanges(gap);
            map->protectedLandRouteCells_.clear();
            auto scene = map->CaptureTerrainConnections();
            const RandomMapGenerator::HighwayOpenEnd cap{alongX ? XY{center.first-8,center.second} : XY{center.first,center.second-8},
                alongX ? 0 : 1,end+(alongX ? 0 : 3)};
            Check(HighwayNetworks(scene).size() == 2,"the two caps start in different paved components");
            Check(map->PlacePlannedHighway(scene,{},&cap),"the route can target an existing cap without an intervening obstacle");
            scene = map->CaptureTerrainConnections();
            Check(HighwayNetworks(scene).size() == 1 && CheckScene(scene).HardErrors() == 0,
                "both caps are replaced by a continuous legal junction");
        }

        auto returned = flat;
        const auto paint = [&](size_t slot,XY at) {
            const auto& piece = MapGenHighways::Pieces[slot];
            const int tile = MapGenHighways::TileFor(piece,road,end,map->pavedRoadSlopesIndex_);
            for (const auto& part : returned.roadShapes.at(tile).frames)
                returned.cells.at({at.first-piece.centerX+part.x,at.second-piece.centerY+part.y}) = {tile,part.sub,0};
        };
        Check(pave(returned,true,-7,13),"a straight native road supplies both sides of the loop fixture");
        paint(5,center);
        paint(5,{center.first+6,center.second});
        paint(9,{center.first,center.second+6});
        paint(12,{center.first+6,center.second+6});
        for (int offset = 3; offset <= 4; ++offset) paint(0,{center.first+offset,center.second+6});
        for (int offset = 2; offset <= 3; ++offset) paint(1,{center.first+6,center.second+offset});
        for (int offset = 2; offset <= 4; ++offset) paint(1,{center.first,center.second+offset});
        const auto returnProof = CheckScene(returned);
        const bool legalPorts = std::none_of(returnProof.issues.begin(),returnProof.issues.end(),[](const Issue& issue) {
            return issue.hard && issue.code != "highway_bend_spacing";
        });
        Check(legalPorts && HighwayNetworks(returned).size() == 1,
            "the two tees and their U-shaped alternative have legal native ports");
        Check(HighwaySpacingIssue(returned).code == "highway_return_loop",
            "a short return between nearby tees is rejected even though the highway is connected");
    }

    void CentralHighwayConstruction()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(728351,0,100,0);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.highwayDensity = cfg.connectivity = 100;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"the central route fixture initializes with native paving and slopes");
        auto intent = map->DrawHighwayIntents().front();
        intent.through = true;
        const auto longitudinal = [&](int x,int y) { return intent.alongX ? x-intent.center.first : y-intent.center.second; };
        ForCells(*map,[&](MapCell* cell,int x,int y) {
            const int along = std::abs(longitudinal(x,y));
            const int lane = intent.alongX ? y-intent.center.second : x-intent.center.first;
            cell->IsoTileTypeIndex = cell->Height = cell->SlopeIndex = 0;
            cell->Level = along >= 9 && along <= 28 && std::abs(lane) <= intent.width+10 ? 4 : 0;
            cell->OverlayTypeIndex = -1;
            cell->AltFlags = 0;
            map->WorkAt(x,y) = WorkCell();
        });
        map->PlaceCliffs();
        map->CorrectCliffTiles();
        map->RepairCliffPieces();
        map->ResolveTerrainSeams();
        map->RepairTerrainConnections();
        const auto before = map->CaptureTerrainConnections();
        const auto proof = CheckScene(before);
        Check(proof.HardErrors() == 0,"two native ridges enclose a valley across the selected center");
        const auto survey = map->SurveyElevatedBridges(before,proof.pieces,true);
        if (!map->PlacePlannedHighway(before,survey,nullptr,false,false,&intent)) {
            Check(false,"the chosen route crosses both ridges and the intervening valley");
            return;
        }
        const auto built = map->CaptureTerrainConnections();
        int pavingSlopes = 0, dryCrest = 0;
        std::array<bool,2> pavedCrests{};
        for (const auto& [at,cell] : built.cells) {
            pavingSlopes += cell.tile >= map->pavedRoadSlopesIndex_ && cell.tile < map->pavedRoadSlopesIndex_+4;
            dryCrest += cell.level >= 4 && !built.roadShapes.count(cell.tile);
            const int along = longitudinal(at.first,at.second);
            if (std::abs(along) >= 12 && std::abs(along) <= 25 && cell.level == 4 && built.roadShapes.count(cell.tile))
                pavedCrests[along > 0] = true;
        }
        Check(CheckScene(built).HardErrors() == 0 && HighwayNetworks(built).size() == 1
            && pavedCrests[0] && pavedCrests[1] && pavingSlopes >= 24 && dryCrest > 1200,
            "one legal highway crosses both native crests via grades while the surrounding walls stay raised");
        Check(std::none_of(built.cells.begin(),built.cells.end(),[&](const auto& entry) {
            const auto shape = built.roadShapes.find(entry.second.tile);
            return shape != built.roadShapes.end() && shape->second.family == static_cast<int>(MapGenHighways::Family::End);
        }),"the route crosses both ridges and leaves the map in both directions");
    }

    void HighwayBridgeMapExit()
    {
        using namespace MapGenConnections;
        Snapshot water;
        water.mapWidth = water.mapHeight = 10;
        water.shapes[322] = Shape{};
        auto& art = water.shapes[322];
        art.tile = 322;
        art.slot = 9;
        art.kind = Kind::Water;
        art.width = art.height = 1;
        art.frames.push_back({0,0,0,0,0,9});
        for (int x = 1; x <= 20; ++x) for (int y = 1; y <= 20; ++y)
            if (!OutsideMap(water,{x,y})) water.cells[{x,y}] = {322,0,2};
        for (bool alongX : {true,false}) for (bool openFirst : {false,true}) {
            auto trial = water;
            const int station = openFirst ? 1 : 10;
            const XY first = alongX ? XY{station,10} : XY{10,station};
            int painted = 0;
            Check(StageElevatedDeck(trial,first,alongX,10,2,true,openFirst,!openFirst,&painted),
                "a one-bank paved deck stops with a native break before the map border");
            const XY broken = alongX ? XY{openFirst ? 11-painted : 9+painted,10}
                : XY{10,openFirst ? 11-painted : 9+painted};
            const auto art = MapGenBridgeTiles::HighDamage(alongX,true);
            Check(painted == 8 && trial.cells.at(broken).overlayData == (openFirst ? art.farEnd : art.nearEnd),
                "the open end uses the native break for each direction");
            Check(CheckScene(trial).Count("wood_bridge_head") == 1,
                "the offshore break is legal and the landward end still needs a native head");
            trial.cells.at(broken).overlayData = MapGenBridgeTiles::IntactHighFrame(alongX);
            Check(CheckScene(trial).Count("wood_bridge_head") == 2,
                "missing open-sea rows without a native break still require a head");
            trial = water;
            Check(!StageElevatedDeck(trial,first,alongX,10,2,false,openFirst,!openFirst),
                "a wooden bridge still requires a head at both ends");
            auto lip = water;
            const int edge = openFirst ? 1 : 19, outward = openFirst ? -1 : 1;
            const XY rim = alongX ? XY{edge,10} : XY{10,edge};
            for (int lane=-1; lane<=1; ++lane) {
                const XY at = alongX ? XY{edge,10+lane} : XY{10+lane,edge};
                if (!OutsideMap(lip,at)) lip.cells.at(at).tile = 0;
            }
            auto& end = lip.cells.at(rim);
            end.overlay = MapGenBridgeTiles::HighOverlay(alongX,true);
            end.overlayData = MapGenBridgeTiles::IntactHighFrame(alongX);
            Check(PavedBridgeLeavesMap(lip,rim,alongX,outward,2), "intact paved deck exits over a flat edge");
            end.ramp = 1;
            Check(!PavedBridgeLeavesMap(lip,rim,alongX,outward,2), "exit still requires clearance");
            end.ramp = 0;
            end.overlay = MapGenBridgeTiles::HighOverlay(alongX,false);
            Check(!PavedBridgeLeavesMap(lip,rim,alongX,outward,2), "no wooden exit over flat land");
            end.overlay = MapGenBridgeTiles::HighOverlay(alongX,true);
            ++end.overlayData;
            Check(!PavedBridgeLeavesMap(lip,rim,alongX,outward,2), "a missing or damaged end needs its head");
        }
        auto cropped = water;
        cropped.localSize = {2,2,6,6};
        const XY hiddenBank{18,10};
        const XY lastPlayableLane{16,11};
        cropped.cells.at(hiddenBank).tile = 0;
        auto& wetShore = cropped.shapes[92];
        wetShore.tile = 92;
        wetShore.kind = Kind::Shore;
        wetShore.width = wetShore.height = 1;
        wetShore.frames.push_back({0,0,0,0,0,10});
        cropped.cells.at(lastPlayableLane).tile = wetShore.tile;
        auto dry = cropped;
        dry.shapes[92].frames.front().terrain = 14;
        Check(!PavedBridgeLeavesMap(cropped,{16,10},true,1,2)
            && !PavedScenicBridgeLeavesMap(cropped,{15,10},true,1,2)
            && !PavedScenicBridgeLeavesMap(dry,{16,10},true,1,2)
            && PavedScenicBridgeLeavesMap(cropped,{16,10},true,1,2),
            "the full tread reaches the playable edge over wet shore before the hidden bank");
        Check(StageElevatedDeck(cropped,{8,10},true,9,2,true,false,true)
            && CheckScene(cropped).Count("wood_bridge_head") == 1 && cropped.cells.at(hiddenBank).tile == 0,
            "the independent native audit accepts the open deck and retains the hidden shore");
        Check(BridgeRepairSpans(cropped).empty() && !cropped.scenicHighwayDecks.empty(),
            "the playable-edge exit has a detached break and no repair span");
    }

    void HighwayScenicPierVariants()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(317,0,0,55);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 80;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"native bridge pier fixture initializes");
        auto water = map->CaptureTerrainConnections();
        for (auto& [at,cell] : water.cells) cell = Cell{map->waterTileIndex_+8,0,0};
        int allStanding = 0, allFootings = 0;
        for (bool alongX : {true,false}) for (bool openFirst : {true,false}) {
            auto trial = water;
            trial.pierSeed = 42;
            // Leave room for at least two detached 12–20 cell intervals
            // while keeping each open terminus at the same physical edge.
            const XY first = alongX ? XY{openFirst ? 21 : 76,100} : XY{100,openFirst ? 21 : 76};
            Check(StageElevatedDeck(trial,first,alongX,65,0,true,openFirst,!openFirst),
                "native decorative high deck fits each direction");
            int standing = 0, footings = 0, overlay = 0;
            XY wreckTop{-1,-1};
            for (const auto& [at,cell] : trial.cells) {
                const auto shape = trial.shapes.find(cell.tile);
                if (shape == trial.shapes.end() || !shape->second.pavedBridge
                    || !MapGenBridgeTiles::BrokenPavedPier(shape->second.slot-1,alongX)) continue;
                if (shape->second.slot == MapGenBridgeTiles::BrokenPavedPierOffset(alongX)+1) ++standing;
                else ++footings;
                overlay += cell.overlay >= 0;
                if (cell.level == 4) wreckTop = at;
            }
            allStanding += standing;
            allFootings += footings;
            Check(standing+footings >= 20 && overlay == 0,
                "several detached piers extend towards all four map edges without deck overlays");
            const auto proof = CheckScene(trial);
            std::vector<int> stations;
            for (const auto& p : proof.pieces) {
                const auto& art = trial.shapes.at(p.tile);
                if (p.complete && art.pavedBridge && art.slot >= MapGenBridgeTiles::PavedPierOffset(alongX)+1
                    && art.slot <= MapGenBridgeTiles::BrokenPavedPierOffset(alongX)+2)
                    stations.push_back(alongX ? p.x : p.y);
            }
            std::sort(stations.begin(),stations.end());
            Check(std::adjacent_find(stations.begin(),stations.end(),[](int a,int b) { return b-a < 12 || b-a > 20; })
                == stations.end(),"standing and broken piers stay 12 to 20 cells apart over open water");
            Check(proof.Count("highway_bridge_pier_seam") == 0,
                "each fitted pier has pavement on its intact faces");
            Check(BridgeRepairSpans(trial).empty() && trial.bridgeRepairHuts.empty(),
                "an isolated damaged support supplies no repair span or hut");
            if (!trial.scenicHighwayDecks.empty() && wreckTop.first >= 0) for (bool repairable : {false,true}) {
                const WheelNetwork travel(trial,{},false,repairable);
                const int deck = travel.Component(*trial.scenicHighwayDecks.begin());
                Check(deck >= 0 && travel.Component(wreckTop) != deck,
                    "damaged support stays disconnected from the bridge even when repairable");
            }
        }
        Check(allStanding >= 10 && allFootings >= 10,"the sampled exits include both forms of detached pier");
        for (bool alongX : {true,false}) for (int intact : {-1,1}) {
            auto trial = water;
            const int slot = MapGenBridgeTiles::PavedPierOffset(alongX) + (intact > 0 ? 1 : 2) + 1;
            const auto shape = std::find_if(trial.shapes.begin(),trial.shapes.end(),[&](const auto& e) {
                return e.second.pavedBridge && e.second.slot == slot;
            });
            Check(shape != trial.shapes.end(),"native one-sided damaged support exists");
            if (shape == trial.shapes.end()) continue;
            const XY center{100,100};
            const XY origin{center.first-2*!alongX,center.second-2*alongX};
            for (const auto& frame : shape->second.frames)
                trial.cells.at({origin.first+frame.x,origin.second+frame.y}) = Cell{shape->first,frame.sub,frame.z};
            const auto row = [&](int side) -> XY {return {center.first+alongX*side,center.second+!alongX*side};};
            for (int side : {-1,1}) {
                auto& cell = trial.cells.at(row(side));
                cell.overlay = MapGenBridgeTiles::HighOverlay(alongX,true);
                cell.overlayData = MapGenBridgeTiles::IntactHighFrame(alongX);
            }
            for (bool repairable : {false,true}) {
                const WheelNetwork travel(trial,{},false,repairable);
                Check(travel.Component(row(intact)) >= 0 && travel.Component(row(-intact)) >= 0
                    && travel.Component(row(intact)) != travel.Component(row(-intact)),
                    "a damaged pier face blocks wheel and repairable travel");
                Check(travel.Component(center) >= 0 && travel.Component(center) == travel.Component(row(intact)),
                    "the intact face remains wheel-connected to its native pier");
            }
            Check(CheckScene(trial).Count("highway_bridge_pier_seam") > 0,
                "the damaged side rejects a deck overlay");
            trial.cells.at(row(-intact)).overlay = -1;
            Check(CheckScene(trial).Count("highway_bridge_pier_seam") == 0,
                "the intact side may meet a deck overlay");
        }
    }

    void RegionalTerrainPublication()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(317,0,0);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 64;
        LoadTheaterFixture(*map,0);
        if (!map->GenerateMapBody(cfg)) {
            Check(false,"regional publication fixture initializes");
            return;
        }
        const auto catalogue = map->CaptureTerrainCatalogue();
        const auto shore = std::find_if(catalogue.shapes.begin(),catalogue.shapes.end(),[](const auto& art) {
            return art.second.kind == Kind::Shore && std::any_of(art.second.frames.begin(),art.second.frames.end(),
                [](const Frame& frame) { return frame.terrain == 9 || frame.terrain == 10; });
        });
        if (shore == catalogue.shapes.end()) {
            Check(false,"regional publication fixture has a wet shore frame");
            return;
        }
        const auto paving = std::find_if(catalogue.roadShapes.begin(),catalogue.roadShapes.end(),[](const auto& art) {
            return art.second.family >= 0;
        });
        if (paving == catalogue.roadShapes.end()) {
            Check(false,"regional publication fixture has paved road art");
            return;
        }
        const auto wet = std::find_if(shore->second.frames.begin(),shore->second.frames.end(),
            [](const Frame& frame) { return frame.terrain == 9 || frame.terrain == 10; });
        const int transition = map->waterCliffsIndex_+22;
        Check(catalogue.shapes.count(transition) && !IsOrdinaryContour(catalogue.shapes.at(transition)),
              "a water-land transition belongs to the anchor phase");

        const auto* output = map->GetCellAt(40,40);
        const auto originalTile = output->IsoTileTypeIndex;
        const auto originalLevel = output->Level;
        RandomMapGenerator::RegionalLayoutDraft layout(*map);
        auto* scratch = map->GetCellAt(40,40);
        scratch->IsoTileTypeIndex = shore->first;
        scratch->Height = wet->sub;
        scratch->Level = 4;
        map->GetCellAt(41,40)->IsoTileTypeIndex = transition;
        map->GetCellAt(41,40)->Level = 8;
        map->plannedPlateauBasinEdits_[{42,40}] = {map->WaterFillTile(),0,0,0};
        auto* draftPavement = map->GetCellAt(43,40);
        draftPavement->IsoTileTypeIndex = paving->first;
        draftPavement->Height = draftPavement->SlopeIndex = 0;
        draftPavement->OverlayTypeIndex = -1;
        const auto elevations = layout.CaptureSurfacePlan(true);
        const auto draft = map->CaptureTerrainConnections();
        layout.SelectDraft(false);
        Check(map->GetCellAt(40,40)==output && draft.cells.at({40,40}).tile==shore->first
              && output->IsoTileTypeIndex==originalTile && output->Level==originalLevel,
              "capturing the height preview leaves the draft and output cell pools intact");
        Check(elevations.cells.at({40,40}).tile==map->WaterFillTile()
              && elevations.cells.at({41,40}).tile!=transition && elevations.cells.at({41,40}).level==8
              && elevations.cells.at({42,40}).tile==map->WaterFillTile() && elevations.cells.at({42,40}).level==0,
              "the height preview includes the basin floor and the junction height without native art");

        layout.SelectDraft(true);
        RandomMapGenerator::RegionalContourPlan contours;
        contours.frames.emplace_back(XY{40,40}, Cell{0});
        contours.frames.emplace_back(XY{44,40}, Cell{paving->first});
        XY conflict;
        Check(layout.PrepareOrdinaryContours(contours,conflict),"the approved contour handoff respects fixed terrain");
        Check(map->GetCellAt(41,40)->IsoTileTypeIndex==transition && map->GetCellAt(40,40)==scratch
              && scratch->IsoTileTypeIndex==shore->first && contours.frames.size()==1
              && map->GetCellAt(43,40)->IsoTileTypeIndex==paving->first,
              "the contour handoff preserves working shore and pavement and drops a superseded frame");
        map->PublishRegionalContourFrames(contours);
        Check(scratch->IsoTileTypeIndex==shore->first && output->IsoTileTypeIndex==originalTile
              && output->Level==originalLevel,
              "native contour construction changes only the draft");
        layout.PublishTerrain();
        Check(map->GetCellAt(40,40)==output && map->GetCellAt(41,40)->IsoTileTypeIndex==transition,
              "the accepted junction and ordinary contours switch to the output pool together");
        Check(output->IsoTileTypeIndex==shore->first && output->Height==wet->sub && output->Level==4,
              "the shared contour pass restores the approved native image and datum");
        Check(map->GetCellAt(44,40)->IsoTileTypeIndex==paving->first,
              "the ordinary contour pass installs the deferred flat road from its frozen plan");

        // Freezing reads deferred frames in publication order and takes
        // bridge overlays from the live grid, even over a contour frame.
        map->config_.highwayDensity = 100;
        map->GetCellAt(43,40)->IsoTileTypeIndex = 0;
        map->GetCellAt(44,40)->OverlayTypeIndex = MapGenBridgeTiles::HighOverlay(true,true);
        map->GetCellAt(45,40)->IsoTileTypeIndex = paving->first;
        map->GetCellAt(45,40)->OverlayTypeIndex = -1;
        RandomMapGenerator::RegionalContourPlan pending;
        pending.frames.emplace_back(XY{45,40},Cell{paving->first});
        pending.frames.emplace_back(XY{43,40},Cell{paving->first});
        pending.frames.emplace_back(XY{44,40},Cell{map->WaterFillTile()});
        pending.frames.emplace_back(XY{45,40},Cell{0});
        map->FreezeRegionalHighwayPlan(pending);
        const auto planned = [&](XY at) {
            return std::binary_search(map->frozenHighwayPaving_.begin(),map->frozenHighwayPaving_.end(),at);
        };
        Check(planned({43,40}) && planned({44,40}) && !planned({45,40}),
            "the frozen network includes deferred paving and bridge overlays and honors later frame overrides");

        map->PublishRegionalContourFrames(pending);
        const auto frozen = map->CaptureTerrainConnections(false,false);
        Check(frozen.cells.at({43,40}).locked && frozen.cells.at({44,40}).locked
            && !frozen.cells.at({45,40}).locked,
            "cliff construction sees the actual paved cells and bridge overlays as fixed, and can use the released terrain");

        const auto wall = std::find_if(catalogue.shapes.begin(),catalogue.shapes.end(),[](const auto& art) {
            return art.second.kind == Kind::Cliff && art.second.frames.size() > 1;
        });
        Check(wall != catalogue.shapes.end(),"regional publication fixture has a multi-cell cliff");
        if (wall != catalogue.shapes.end()) {
            RandomMapGenerator::RegionalContourPlan displaced;
            for (const auto& part : wall->second.frames) {
                displaced.frames.emplace_back(XY{60+part.x,61+part.y},Cell{wall->first,part.sub,part.z,part.ramp});
            }
            const auto fixedAt = displaced.frames.front().first;
            auto* fixed = map->GetCellAt(fixedAt.first,fixedAt.second);
            fixed->IsoTileTypeIndex = paving->first;
            auto reservations = std::make_shared<TerrainReservations>();
            reservations->frames.insert(fixedAt);
            map->frozenTerrainReservations_ = std::move(reservations);
            displaced.frames.emplace_back(XY{65,60},Cell{paving->first});
            Check(layout.PrepareOrdinaryContours(displaced,conflict) && displaced.frames.size() == 1
                && displaced.frames.front().first == XY{65,60} && fixed->IsoTileTypeIndex == paving->first,
                "a displaced cliff yields its whole image while the fixed paving and unrelated frames survive");
        }
        map->Cleanup();
    }

    void FrozenHighwayPavement()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        constexpr int Straight = 100, TrailJunction = Straight+15;
        map->pavedRoadsIndex_ = Straight;
        map->tileCellAttrs_.resize(TrailJunction+1);
        TileCellAttr paved{};
        paved.hasFrame = true;
        paved.terrainType = 11;
        auto dirt = paved;
        dirt.terrainType = 13;
        map->tileCellAttrs_[TrailJunction] = {paved,dirt};
        Snapshot scene;
        scene.roadShapes[Straight].family = scene.roadShapes[TrailJunction].family = 0;

        // The second planned cell was omitted during construction. A late
        // trail entrance may occupy dirt frames outside those coordinates.
        map->frozenHighwayPaving_ = {{32,32},{32,33}};
        Cell extraDeck{TrailJunction,1};
        extraDeck.overlay = MapGenBridgeTiles::HighOverlay(true,true);
        scene.cells.Assign({{{32,32},Cell{Straight,0}},{{33,32},Cell{TrailJunction,1}},
            {{34,32},Cell{TrailJunction,0}},{{35,32},extraDeck}});

        std::vector<Issue> issues;
        map->AuditFrozenHighwayPaving(scene,issues);
        Check(issues.size() == 2,"only new asphalt and the new bridge deck are changes outside the plan");
        if (issues.size() != 2) return;
        Check(issues[0].code == "highway_outside_plan" && issues[0].x == 34 && issues[0].hard,
            "the paved frame reports a hard error with its coordinate");
        Check(issues[1].code == "highway_outside_plan" && issues[1].x == 35 && issues[1].hard,
            "a bridge overlay is reported even over a dirt frame");
    }

    void HighwayCoastMapExit()
    {
        using namespace MapGenConnections;
        for (const bool elevated : {false,true}) {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(317,0,0,55);
            const int side = elevated ? 100 : 80;
            cfg.overrideMapWidth = cfg.overrideMapHeight = side;
            cfg.highwayDensity = 100;
            cfg.connectivity = elevated ? 100 : 0;
            LoadTheaterFixture(*map,0);
            Check(map->GenerateMapBody(cfg),"the coastal road exit fixture initializes");
            map->baseLevel_ = 0;
            ForCells(*map,[&](MapCell* cell,int x,int y) {
                const bool wet = y >= 124;
                cell->IsoTileTypeIndex = wet ? map->waterTileIndex_+8 : 0;
                cell->Height = cell->SlopeIndex = cell->Level = 0;
                cell->OverlayTypeIndex = -1;
                cell->AltFlags = 0;
                auto& work = map->WorkAt(x,y);
                work = WorkCell();
                work.data[14] = wet ? 7 : 0;
            });
            Check(map->BuildWaterShore(7,0,true),"the water strip has native shore tiles");
            map->PrepareWaterShores();
            if (elevated) {
                // This upper reach has its own dry cliff several rows back
                // from the same low shore. It supplies a real high head.
                ForCells(*map,[](MapCell* cell,int x,int y) {
                    if (x >= 80 && x <= 124 && y >= 85 && y <= 116) cell->Level = 4;
                });
                map->PlaceCliffs();
                map->CorrectCliffTiles();
                map->RepairCliffPieces();
                map->ResolveTerrainSeams();
            }
            map->RepairTerrainConnections();
            if (elevated) {
                // This wide sea lane has room beside its piers. A reservation
                // for island separation must not suppress every support.
                map->islandSeaLanes_.assign(map->GetWorkCellCount(),0);
                ForCells(*map,[&](MapCell*,int x,int y) {
                    if (y >= 124) map->islandSeaLanes_[x+map->size_.workSide*y] = 1;
                });
            }
            auto scene = map->CaptureTerrainConnections();
            const XY cap{105,116};
            const int straight = map->pavedRoadsIndex_+1;
            const int first = cap.second-8;
            for (int station = first; station <= cap.second; ++station) {
                const int tile = station == first ? map->pavedRoadEndsIndex_+1
                    : station == cap.second ? map->pavedRoadEndsIndex_+3 : straight;
                for (const auto& frame : scene.roadShapes.at(tile).frames)
                    scene.cells.at({cap.first-1+frame.x,station+frame.y}) = Cell{tile,frame.sub,elevated ? 4 : 0};
            }
            const auto audit = CheckScene(scene);
            Check(audit.HardErrors() == 0,"the original cap and coast are both legal");
            map->ApplyTerrainConnectionChanges(scene);
            const RandomMapGenerator::HighwayOpenEnd departure{cap,1,map->pavedRoadEndsIndex_+3};
            const bool continued = elevated
                ? map->ContinueHighwayOverWater(scene,map->SurveyElevatedBridges(scene,audit.pieces,true,false),departure)
                : map->ContinueHighwayAlongOpenGround(scene,departure);
            Check(continued,elevated ? "a native high head supplies an open elevated deck"
                : "a single-bank low deck leaves the map even at zero connectivity");
            if (!continued) continue;
            const auto finished = map->CaptureTerrainConnections();
            const int edge = 3*side-cap.first;
            const auto deck = finished.cells.at({cap.first,edge}).overlay;
            Check(finished.cells.at(cap).tile == straight && OutsideMap(finished,{cap.first,edge+1})
                && (elevated ? deck < 0 : MapGenBridgeTiles::IntactLowDeck(deck,false,true)),
                "the bridge replaces the land cap and leaves the planned water gap when elevated");
            if (elevated) {
                int rows = 0, broken = 0, piers = 0, wrecks = 0;
                for (int y = cap.second+3; y <= edge; ++y) {
                    const XY at{cap.first,y};
                    const auto& cell = finished.cells.at(at);
                    const auto terminal = ScenicBridgeEndAt(finished,at);
                    broken += terminal && !terminal->alongX && terminal->outward == 1;
                    const auto shape = finished.shapes.find(cell.tile);
                    const bool pier = cell.overlay < 0 && shape != finished.shapes.end() && shape->second.pavedBridge
                        && shape->second.slot == MapGenBridgeTiles::PavedPierOffset(false)+1;
                    piers += pier;
                    wrecks += shape != finished.shapes.end() && shape->second.pavedBridge
                        && MapGenBridgeTiles::BrokenPavedPier(shape->second.slot-1,false);
                    rows += cell.overlay == MapGenBridgeTiles::PavedHighY || pier || terminal.has_value();
                }
                Check(rows >= 10 && broken == 1,"the scenic deck has a substantial approach and one native broken end");
                Check(piers >= 1,"a long offshore approach has a native pier below the intact deck");
                Check(wrecks >= 1,"an isolated native damaged pier remains beyond the broken deck");
            }
            Check(BridgeRepairEnds(finished).size() == 1 && BridgeRepairSpans(finished).empty()
                && finished.bridgeRepairHuts.empty() && map->placedBridges_.empty(),
                "the decorative exit has one land head and no repair span or huts");
            Check(CheckScene(finished).HardErrors() == 0,"all native approaches and coast seams still close");
        }
    }

    void PavedLowBridgeTravelBenefit()
    {
        using namespace MapGenConnections;
        using namespace MapGenBridgeTiles;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(912,0,0,0);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 100;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"the paved low bridge fixture initializes");
        const auto native = map->CaptureTerrainConnections();
        auto dry = Crop(native,79,80,127,120);
        for (auto& [at,cell] : dry.cells) cell = {0,0,0};
        constexpr int Length = 7;
        for (int station = 0; station <= Length; ++station) for (int lane = -1; lane <= 1; ++lane) {
            auto& cell = dry.cells.at({100+station,100+lane});
            cell.overlay = LowOverlay(true,100,station,Length,true);
            cell.overlayData = lane+1;
        }
        const auto measure = [&](int halfWidth) {
            auto bay = dry;
            for (int x = 101; x <= 106; ++x) for (int y = 100-halfWidth; halfWidth >= 0 && y <= 100+halfWidth; ++y)
                bay.cells.at({x,y}).tile = map->waterTileIndex_+8;
            return MeasurePavedLowBridge(bay,{100,100},{107,100});
        };
        const auto dryCrossing = measure(-1), shortDetour = measure(6), longDetour = measure(7);
        Check(dryCrossing.crossing == 9 && dryCrossing.nearbyDetour == 9 && !dryCrossing.WorthBuilding(),
            "a deck above dry ground saves zero wheel steps");
        Check(shortDetour.crossing == 9 && shortDetour.nearbyDetour == 23 && !shortDetour.WorthBuilding(),
            "a detour of fourteen extra wheel steps takes the road inland");
        Check(longDetour.crossing == 9 && longDetour.nearbyDetour == 25 && longDetour.WorthBuilding(),
            "a detour sixteen wheel steps longer admits the native bridge");
    }

    void LowWoodBridgeBenefitAfterPaving()
    {
        using namespace MapGenConnections;
        using namespace MapGenBridgeTiles;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(912,0,0,100);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 100;
        cfg.highwayDensity = 100;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"the bridge benefit fixture initializes");
        ForCells(*map,[&](MapCell* cell,int x,int) {
            cell->IsoTileTypeIndex = x > 100 && x < 121 ? map->waterTileIndex_+8 : 0;
            cell->Height = cell->SlopeIndex = cell->Level = 0;
            cell->OverlayTypeIndex = -1;
            cell->AltFlags = 0;
        });
        for (int center : {100,104,122}) {
            for (int row = 0; row <= 21; ++row) for (int lane = 0; lane < 3; ++lane) {
                auto* cell = map->GetCellAt(100+row,center-1+lane);
                cell->OverlayTypeIndex = LowOverlay(true,100,row,21,center == 100);
                cell->OverlayData = static_cast<uint8_t>(lane);
            }
            map->RecordBridge(100,center-1,1,0,21);
        }
        map->RecheckLowWoodBridgeBenefits();
        const auto scene = map->CaptureTerrainConnections();
        Check(BridgeRepairSpans(scene).size() == 2 && scene.cells.at({104,104}).overlay == -1,
            "a parallel wooden deck is released when paving supplies nearly the same trip");
        Check(Low(scene.cells.at({104,122}).overlay) && PavedLow(scene.cells.at({104,100}).overlay),
            "a useful distant wooden shortcut and the paved crossing both survive");
        const WheelNetwork travel(scene,map->OccupiedLandCells(scene),true,false);
        Check(travel.DistanceAt(travel.RoutesFrom({99,104}),{122,104}) == 29,
            "default wheels reach the opposite bank through the intact replacement");
    }

    void DecorativeElevatedBridge()
    {
        using namespace MapGenConnections;
        using namespace MapGenBridgeTiles;
        for (bool alongX : {true,false}) for (int length : {18,44,70,MapGenWoodBridges::DecorativeSpanMaximum}) {
            Snapshot water;
            const auto at = [alongX](int station,int lane) -> XY {
                return alongX ? XY{station,lane} : XY{lane,station};
            };
            auto& wet = water.shapes[322];
            wet.tile = 322;
            wet.slot = 9;
            wet.kind = Kind::Water;
            wet.width = wet.height = 1;
            wet.frames.push_back({0,0,0,0,0,9});
            const int farShore = 9+length, farRoad = farShore+2;
            for (int s = 4; s <= farRoad+3; ++s) for (int lane = 14; lane <= 18; ++lane)
                water.cells[at(s,lane)] = s >= 9 && s < farShore ? Cell{322} : Cell{0,0,4};
            auto& road = water.roadShapes[293];
            road.straightPavement = true;
            for (const int station : {6,farRoad}) water.cells.at(at(station,16)) = Cell{293,0,4};
            const auto head = [&](int tile,int slot,int station) {
                auto& art = water.shapes[tile];
                art.tile = tile;
                art.kind = Kind::HighBridge;
                art.slot = slot;
                art.pavedBridge = true;
                art.width = art.height = 3;
                art.frames.push_back({0,0,0,4,0,0});
                water.cells.at(at(station,14)) = Cell{tile,0,4};
            };
            head(278,alongX ? 1 : 4,7);
            head(279,alongX ? 3 : 6,farShore);
            auto intact = water;
            const bool single = length <= MapGenWoodBridges::MaxOverlayCells;
            Check(StageElevatedDeck(intact,at(9,16),alongX,length,0,true) == single,"functional decks respect the native span limit");
            if (single) {
                intact.cells.at(at(17,16)).overlay = -1;
                Check(CheckScene(intact).Count("wood_bridge_head") > 0,"one missing row remains a hard bridge error");
            }
            Check(StageDecorativeElevatedDeck(water,at(9,16),alongX,length,0),"each shore accepts its own broken scenery span");
            water.scenicHighwayDecks.clear(); // A saved YRM retains its native art and huts, not working reservations.
            Check(CheckScene(water).Count("wood_bridge_head") == 0 && BridgeRepairSpans(water).empty(),
                "both stubs have native approaches and the scenery supplies no repair hut sites");
            const auto damage = HighDamage(alongX,true);
            const int overlay = HighOverlay(alongX,true);
            const auto count = [&](int frame) {
                return std::count_if(water.cells.begin(),water.cells.end(),[&](const auto& item) {
                    return item.second.overlay == overlay && item.second.overlayData == frame;
                });
            };
            Check(count(damage.nearEnd) == 1 && count(damage.farEnd) == 1,"both sides use their native broken end overlays");
            for (const bool repaired : {false,true}) {
                const WheelNetwork travel(water,{},repaired,false);
                const int entry = travel.Component(at(6,16)), exit = travel.Component(at(farRoad,16));
                Check(entry >= 0 && exit >= 0 && entry != exit,"both native banks stay apart even on the repair network");
            }
        }
    }

    void DryHighwayRelay()
    {
        using namespace MapGenConnections;
        using namespace MapGenWoodBridges;
        const auto verify = [&](RandomMapGenerator& generator, XY a, XY b, int from, int to, int bends, size_t spanCount = 2) {
            const auto original = generator.CaptureTerrainConnections();
            const auto survey = generator.SurveyElevatedBridges(original,CheckScene(original).pieces,true,false);
            const auto headAt = [&](XY at,int direction) -> const RandomMapGenerator::ElevatedBridgeSite* {
                const auto head = std::find_if(survey.sites.begin(),survey.sites.end(),[&](const auto& site) {
                    return site.direction == direction
                        && ApproachCell(Heads[direction],site.head.x,site.head.y,0,0) == at;
                });
                return head == survey.sites.end() ? nullptr : &*head;
            };
            const auto first = headAt(a,from), last = headAt(b,to);
            Check(first && last, "both endpoints are surveyed native bridge mouths");
            if (!first || !last) return;
            Snapshot staged;
            std::vector<XY> centers;
            const bool fitted = generator.StageDryValleyRelay(original,*first,*last,-1,staged,centers);
            Check(fitted, "the valley between the fixed native bridge mouths fits the relay");
            if (!fitted) return;
            if (spanCount == 1) {
                // An unfinished ordinary cliff well away from the deck
                // used to reject the valley while fitting its native heads.
                auto heightDraft = original;
                const XY rawCrest{(a.first+b.first)/2,a.second+18};
                auto& floor = heightDraft.cells.at(rawCrest);
                const int height = floor.level+4;
                floor.level = height;
                const auto unfinished = CheckScene(heightDraft);
                Check(unfinished.Count("unpainted_height_edge") > 0,
                    "the height draft includes an unreconciled ordinary cliff outside the deck");
                Snapshot regional;
                std::vector<XY> plannedCenters;
                const bool planned = generator.StageDryValleyRelay(heightDraft,*first,*last,-1,regional,plannedCenters,true);
                Check(planned && regional.cells.at(rawCrest).level == height,
                    "a valid native deck can enter the road plan without replacing the surrounding height draft");
            }
            Check(!staged.roadShapes.count(staged.cells.at(a).tile) && !staged.roadShapes.count(staged.cells.at(b).tile),
                "the valley transaction leaves both outside approaches to the highway plan");
            const auto pavedExit = [&](XY at,const Head& head) {
                const bool x = head.dx != 0;
                const int tile = generator.pavedRoadsIndex_+!x;
                const auto& art = staged.roadShapes.at(tile);
                bool present;
                do {
                    present = false;
                    const XY origin{at.first-!x,at.second-x};
                    for (const auto& frame : art.frames) {
                        const XY key{origin.first+frame.x,origin.second+frame.y};
                        const auto cell = staged.cells.find(key);
                        if (cell == staged.cells.end()) continue;
                        present = true;
                        if (cell->second.level != 4 || staged.shapes.count(cell->second.tile)
                            || staged.roadShapes.count(cell->second.tile)) return false;
                        cell->second.tile = tile;
                        cell->second.sub = frame.sub;
                        cell->second.ramp = frame.ramp;
                    }
                    at.first -= head.dx;
                    at.second -= head.dy;
                } while (present);
                return true;
            };
            Check(pavedExit(a,Heads[from]) && pavedExit(b,Heads[to]), "each original approach reaches its map edge");
            const auto crossing = FindBalancedHighway(staged,true);
            Check(crossing.Balanced() && crossing.bends == bends, "the connected relay uses the required number of bends");
            const auto spans = BridgeRepairSpans(staged);
            const auto hardErrors = CheckScene(staged).HardErrors();
            Check(spans.size() == spanCount, "the fixed valley uses the required number of distinct elevated spans");
            Check(hardErrors == 0, "the spans, relay platforms and outside approaches close together");
            wchar_t path[32768]{};
            if (spanCount == 3) {
                std::printf("HIGHWAY-WIDE-OFFSET spans=%zu bends=%d hard=%d\n",spans.size(),crossing.bends,hardErrors);
            }
            if (spanCount == 3 && GetEnvironmentVariableW(L"RMG_CAPTURE_VALLEY_CHOICES",path,32768)) {
                generator.ApplyTerrainConnectionChanges(staged);
                for (const auto& [at,c] : staged.cells) {
                    auto* cell = generator.GetCellAt(at.first,at.second);
                    cell->OverlayTypeIndex = c.overlay;
                    cell->OverlayData = static_cast<uint8_t>(c.overlayData);
                }
                generator.outputDir_ = std::filesystem::path(path).wstring()+L"/";
                generator.SaveContourStage(L"wide-valley-offset-");
            }
        };
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(317);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.global.cliffDensity = 100;
        cfg.highwayDensity = 85;
        cfg.connectivity = 100;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg), "the dry highway relay fixture initializes");
        map->baseLevel_ = 4;
        // The straight fixture fits inside the native length limit. Its
        // two banks need only one deck. The offset fixtures below need a relay.
        ForCells(*map,[&](MapCell* cell,int x,int y) {
            cell->IsoTileTypeIndex = cell->Height = cell->SlopeIndex = 0;
            cell->Level = x >= 77 && x <= 105 && y >= 72 && y <= 128 ? 0 : 4;
            cell->OverlayTypeIndex = -1;
            cell->AltFlags = 0;
            map->WorkAt(x,y) = WorkCell();
        });
        map->PlaceCliffs();
        map->CorrectCliffTiles();
        map->RepairCliffPieces();
        map->FillGreenPlaceholders();
        map->RepairTerrainConnections();
        Check(map->AuditTerrainConnections().HardErrors() == 0, "the dry valley has complete native walls");
        verify(*map,{76,100},{106,100},0,1,0,1);

        enum RelayGeometry { Perpendicular, ParallelOffset, WideOffset };
        for (const auto geometry : {Perpendicular,ParallelOffset,WideOffset}) {
            const bool wide = geometry == WideOffset;
            const bool offset = geometry != Perpendicular;
            auto bent = std::make_unique<RandomMapGenerator>();
            auto bentCfg = cfg;
            if (wide) {
                bentCfg.overrideMapWidth = 120;
                bentCfg.overrideMapHeight = 140;
                bentCfg.highwayDensity = 100;
            }
            LoadTheaterFixture(*bent,0);
            Check(bent->GenerateMapBody(bentCfg), "the bent dry relay fixture initializes");
            bent->baseLevel_ = wide ? 0 : 4;
            const int west = wide ? 83 : offset ? 75 : 96, east = wide ? 176 : offset ? 132 : 155;
            const int north = wide ? 88 : offset ? 72 : 106, south = wide ? 172 : offset ? 138 : 154;
            const auto inValley = [&](int x,int y) { return x >= west && x <= east && y >= north && y <= south; };
            ForCells(*bent,[&](MapCell* cell,int x,int y) {
                cell->IsoTileTypeIndex = cell->Height = cell->SlopeIndex = 0;
                cell->Level = inValley(x,y) ? 0 : 4;
                cell->OverlayTypeIndex = -1;
                cell->AltFlags = 0;
                bent->WorkAt(x,y) = WorkCell();
            });
            bent->PlaceCliffs();
            bent->CorrectCliffTiles();
            bent->RepairCliffPieces();
            bent->FillGreenPlaceholders();
            bent->RepairTerrainConnections();
            Check(bent->AuditTerrainConnections().HardErrors() == 0, "the existing valley walls close before the highway scan");
            if (wide) {
                // Both bends must be carried by relay terrain across a gap
                // wider than the old two-deck fit, with a ten-cell offset.
                verify(*bent,{82,120},{177,130},0,1,2,3);
                continue;
            }
            // Leave only the two independent natural bank approaches. The
            // second one is orthogonal, or parallel with a lateral offset.
            ForCells(*bent,[&](MapCell*,int x,int y) {
                const bool westApproach = x < west && std::abs(y-(offset ? 94 : 130)) <= 5;
                const bool farApproach = offset ? x > east && std::abs(y-116) <= 5 : y < north && std::abs(x-140) <= 5;
                if (!inValley(x,y) && !westApproach && !farApproach)
                    bent->highwayTerrainReservation_.emplace(x,y);
            });
            if (offset) verify(*bent,{74,91},{133,114},0,1,2);
            else verify(*bent,{95,126},{136,105},0,2,1);
        }
    }

    void HighwayViaductFromFlatGround()
    {
        using namespace MapGenConnections;
        for (bool alongX : {true,false}) {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(317,0,0,0);
            cfg.landType = RmLandType::Inland;
            cfg.overrideMapWidth = cfg.overrideMapHeight = 120;
            cfg.highwayDensity = cfg.connectivity = 100;
            LoadTheaterFixture(*map,0);
            if (!map->GenerateMapBody(cfg)) {
                Check(false,"the flat viaduct map initializes");
                continue;
            }
            map->baseLevel_ = 2;
            ForCells(*map,[&](MapCell* cell,int x,int y) {
                cell->IsoTileTypeIndex = cell->Height = cell->SlopeIndex = 0;
                cell->Level = 2;
                cell->OverlayTypeIndex = -1;
                cell->AltFlags = 0;
                map->WorkAt(x,y) = WorkCell();
            });
            const auto terrain = map->CaptureTerrainConnections();
            const auto before = CheckScene(terrain);
            const auto survey = map->SurveyElevatedBridges(terrain,before.pieces,true);
            Check(before.HardErrors() == 0 && survey.sites.empty(),"both ends start on flat dry land without a native bridgehead");
            if (alongX) {
                const auto recipes = map->SurveyHighwayGradeFootprints(terrain);
                auto kit = Crop(terrain,0,0,-1,-1);
                kit.mapWidth = kit.mapHeight = kit.baseLevel = 0;
                for (const auto& direction : *recipes) {
                    Check(std::any_of(direction.begin(),direction.end(),[](const auto& grade) {
                        return grade.crestRows == 0;
                    }),"every direction still offers a tight paved grade");
                    for (const auto& grade : direction) {
                        kit.cells.Assign(grade.cells);
                        const auto pieces = SurveyCliffContourImages(kit);
                        RampFlankPairs ramp;
                        Check(CliffDirectionRuns(kit,pieces,&ramp).empty() && ramp.size()==1,
                            "each grade recipe provides exactly one complete native ramp");
                    }
                }
            }
            const RandomMapGenerator::HighwayIntent intent{{120,120},alongX,14,true};
            const auto previousBridges = map->placedBridges_.size();
            const auto previousGuides = map->elevatedHighwayGuides_.size();
            const auto previousAprons = map->protectedLandRouteCells_;
            RandomMapGenerator::HighwayConstruction construction;
            if (!map->PlacePlannedHighway(terrain,survey,nullptr,false,false,&intent,false,nullptr,nullptr,&construction)) {
                Check(false,"the central planner builds a raised through route");
                continue;
            }
            const auto unchanged = map->CaptureTerrainConnections();
            Check(std::all_of(terrain.cells.begin(),terrain.cells.end(),[&](const auto& entry) {
                const auto& a = entry.second;
                const auto& b = unchanged.cells.at(entry.first);
                return std::tie(a.tile,a.sub,a.level,a.ramp,a.overlay,a.overlayData)
                    == std::tie(b.tile,b.sub,b.level,b.ramp,b.overlay,b.overlayData);
            }) && map->placedBridges_.size() == previousBridges && map->elevatedHighwayGuides_.size() == previousGuides
                && map->protectedLandRouteCells_ == previousAprons,
                "drafting the complete viaduct leaves the map and bridge records alone");
            Check(!construction.bridges.empty(),"the accepted draft contains actual bridge records");
            RandomMapGenerator::RegionalContourPlan contours;
            map->PublishRegionalHighwayConstruction(terrain,std::move(construction),contours);
            map->FreezeRegionalHighwayPlan(contours);
            Check(contours.pavedBridgeHeads.size() >= 4 && std::all_of(contours.pavedBridgeHeads.begin(),
                contours.pavedBridgeHeads.end(),[&](const Placement& head) {
                    const auto& art = terrain.shapes.at(head.tile);
                    return art.kind == Kind::HighBridge && art.pavedBridge && art.ports.size() == 2;
                }),"the regional plan freezes each real abutment and does not register intermediate piers");
            map->PublishRegionalContourFrames(contours);
            const auto finished = map->CaptureTerrainConnections();
            const auto decks = BridgeRepairSpans(finished);
            int slopes = 0;
            for (const auto& [at,cell] : finished.cells)
                slopes += MapGenHighways::InSet(cell.tile,map->pavedRoadSlopesIndex_,4);
            Check(decks.size() >= 2 && slopes == 24,"the viaduct has multiple dry decks and two full three-lane grades");
            const WheelNetwork wheels(finished,{},false,false);
            const auto networks = HighwayNetworks(finished);
            Check(networks.size() == 1 && !networks.front().empty()
                && std::all_of(networks.front().begin(),networks.front().end(),[&](XY at) {
                    return wheels.Component(at) >= 0 && wheels.Component(at) == wheels.Component(networks.front().front());
                }),"the raised route and both grades belong to the same playable road network");
            const auto proof = CheckScene(finished);
            Check(proof.HardErrors() == 0,"the fitted banks, dry bridges and intermediate cliffs have no hard seam error");
            Check(CliffDirectionRuns(finished,proof).empty(),"the native bridgebanks and relay shelf meet the cliff direction limit");
            constexpr int dx[]{0,1,0,-1}, dy[]{-1,0,1,0};
            bool rejoined = false;
            for (const auto& head : contours.pavedBridgeHeads) {
                for (const auto& port : finished.shapes.at(head.tile).ports) {
                    const auto& neighbor = finished.cells.at({head.x+port.x+dx[port.dir],head.y+port.y+dy[port.dir]});
                    const auto art = finished.shapes.find(neighbor.tile);
                    if (art == finished.shapes.end() || art->second.kind != Kind::Cliff) continue;
                    const auto member = std::find_if(art->second.frames.begin(),art->second.frames.end(),[&](const Frame& frame) {
                        return frame.sub == neighbor.sub;
                    });
                    if (member == art->second.frames.end()) continue;
                    const XY origin{head.x+port.x+dx[port.dir]-member->x,head.y+port.y+dy[port.dir]-member->y};
                    // Replay the frozen bridgehead against the bare height
                    // field where one ordinary return still needs paving.
                    std::vector<std::pair<MapCell*,MapCell>> bare;
                    for (const auto& frame : art->second.frames) {
                        auto* cell = map->GetCellAt(origin.first+frame.x,origin.second+frame.y);
                        bare.emplace_back(cell,*cell);
                        cell->IsoTileTypeIndex = cell->Height = cell->SlopeIndex = 0;
                    }
                    if (map->JoinFixedHighwayCliffPort(finished,head,port)) {
                        const auto revised = map->CaptureTerrainConnections();
                        rejoined = CheckScene(revised).HardErrors() == 0
                            && BridgeRepairSpans(revised).size() == decks.size()
                            && std::all_of(map->frozenHighwayPaving_.begin(),map->frozenHighwayPaving_.end(),[&](XY at) {
                                const auto& a = finished.cells.at(at);
                                const auto& b = revised.cells.at(at);
                                return std::tie(a.tile,a.sub,a.level,a.ramp,a.overlay,a.overlayData)
                                    == std::tie(b.tile,b.sub,b.level,b.ramp,b.overlay,b.overlayData);
                            });
                        break;
                    }
                    for (const auto& [cell,original] : bare) *cell = original;
                }
                if (rejoined) break;
            }
            Check(rejoined,"the ordinary cliff join reconnects a dry bridge socket without rebuilding any of the frozen road");
            if (const char* destination = std::getenv("RMG_CAPTURE_VIADUCT"); destination && *destination) {
                const std::filesystem::path directory(destination);
                std::filesystem::create_directories(directory);
                WriteConnectionState(*map,directory/(alongX ? "east-west.state" : "north-south.state"));
            }
        }
    }

    void WideDryHighwayValleyChoice()
    {
        using namespace MapGenConnections;
        auto cfg = Config(317,0,100,0);
        cfg.overrideMapWidth = 120;
        cfg.overrideMapHeight = 140;
        cfg.highwayDensity = cfg.connectivity = 100;
        const XY first{82,130}, last{177,130};
        std::vector<XY> groundRoad;
        for (bool relay : {false,true}) {
            auto map = std::make_unique<RandomMapGenerator>();
            LoadTheaterFixture(*map,0);
            Check(map->GenerateMapBody(cfg),"both choices start on the same wide native valley");
            map->baseLevel_ = 0;
            ForCells(*map,[&](MapCell* cell,int x,int y) {
                cell->IsoTileTypeIndex = cell->Height = cell->SlopeIndex = 0;
                cell->Level = x > first.first && x < last.first && y >= 88 && y <= 172 ? 0 : 4;
                cell->OverlayTypeIndex = -1;
                cell->AltFlags = 0;
                map->WorkAt(x,y) = WorkCell();
            });
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            map->FillGreenPlaceholders();
            map->RepairTerrainConnections();
            auto terrain = map->CaptureTerrainConnections();
            for (auto& [at,cell] : terrain.cells)
                if (std::abs(at.second-130) > (at.first < 62 || at.first > 196 ? 1 : 15)) cell.locked = true;
            const auto before = CheckScene(terrain);
            Check(before.HardErrors() == 0,"the wide lowland and native banks close before highway work");
            const auto survey = map->SurveyElevatedBridges(terrain,before.pieces,true);
            for (uint32_t seed = 1; seed < 100; ++seed) {
                const auto salt = map->CoordHash(last.first,last.second,seed ^ 0x4D1A95u);
                if ((map->CoordHash(first.first,first.second,salt)%3 == 0) != relay) continue;
                map->config_.mapRngSeed = seed;
                break;
            }
            wchar_t path[32768]{};
            const bool capture = GetEnvironmentVariableW(L"RMG_CAPTURE_VALLEY_CHOICES",path,32768) != 0;
            if (capture) {
                map->outputDir_ = std::filesystem::path(path).wstring()+L"/";
                map->SaveContourStage(L"wide-valley-before-",&terrain);
            }
            Check(map->PlacePlannedHighway(terrain,survey,nullptr,false,true),"the main highway crosses the entire wide valley");
            const auto finished = map->CaptureTerrainConnections();
            const auto road = FindBalancedHighway(finished,true);
            Check(road.Balanced() && road.bends == 0 && HighwayNetworks(finished).size() == 1,
                "each wide-valley choice leaves one continuous through road");
            if (!relay) groundRoad = road.centerline;
            else Check(groundRoad == road.centerline,"both choices cross the same valley alignment");
            const auto bridges = BridgeRepairSpans(finished);
            Check(bridges.size() == (relay ? 3u : 0u),"the seeds choose either two ramps or three distinct bridge decks");
            int slopes = 0;
            for (const auto& [at,c] : finished.cells)
                slopes += MapGenHighways::InSet(c.tile,map->pavedRoadSlopesIndex_,4);
            Check(slopes == (relay ? 0 : 24),"ground traffic uses a complete four-row incline on each bank");
            const auto proof = CheckScene(finished);
            Check(proof.HardErrors() == 0,"the complete dry-valley construction passes native validation");
            const auto directions = CliffDirectionRuns(finished,proof);
            Check(!FirstOverlongNewRamp(terrain,finished,directions)
                && PreservesNativeDirections(CliffDirectionRuns(terrain,before),directions),
                "neither route creates an overlong ramp tread or extends the valley's existing straight walls");
            std::printf("HIGHWAY-WIDE-VALLEY seed=%u bridges=%zu paved-slope-cells=%d\n",
                map->config_.mapRngSeed,bridges.size(),slopes);
            if (capture) {
                map->SaveContourStage(relay ? L"wide-valley-bridges-" : L"wide-valley-slopes-");
            }
        }
    }

    void DryHighwayValleyChoice()
    {
        using namespace MapGenConnections;
        auto cfg = Config(317);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.global.cliffDensity = 100;
        cfg.highwayDensity = 100;
        cfg.connectivity = 100;
        std::vector<XY> ordinaryCenterline;
        for (int choice : {0,1,2}) {
            const bool seededRelay = choice == 1;
            const bool blockedSlope = choice == 2;
            auto map = std::make_unique<RandomMapGenerator>();
            LoadTheaterFixture(*map,0);
            Check(map->GenerateMapBody(cfg),"both route variants start on the same native valley");
            map->baseLevel_ = 0;
            ForCells(*map,[&](MapCell* cell,int x,int y) {
                cell->IsoTileTypeIndex = cell->Height = cell->SlopeIndex = 0;
                cell->Level = x >= 77 && x <= 122 && y >= 72 && y <= 128 ? 0 : 4;
                cell->OverlayTypeIndex = -1;
                cell->AltFlags = 0;
                map->WorkAt(x,y) = WorkCell();
            });
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            map->FillGreenPlaceholders();
            map->RepairTerrainConnections();
            auto terrain = map->CaptureTerrainConnections();
            for (auto& [at,cell] : terrain.cells) {
                if (std::abs(at.second-100) > (at.first < 50 || at.first > 150 ? 1 : 14)) cell.locked = true;
                if (blockedSlope && at.first >= 70 && at.first <= 88 && std::abs(at.second-100) > 3) cell.locked = true;
            }
            const auto before = CheckScene(terrain);
            Check(before.HardErrors() == 0,"the common valley and outside approaches are initially valid");
            const auto survey = map->SurveyElevatedBridges(terrain,before.pieces,true);
            for (uint32_t seed = 1; seed < 100; ++seed) {
                const auto salt = map->CoordHash(123,100,seed ^ 0x4D1A95u);
                if ((map->CoordHash(76,100,salt)%3 == 0) != seededRelay) continue;
                map->config_.mapRngSeed = seed;
                break;
            }
            Check(map->PlacePlannedHighway(terrain,survey,nullptr,false,true),"the same highway connects through the valley");
            const auto finished = map->CaptureTerrainConnections();
            const auto road = FindBalancedHighway(finished,true);
            Check(road.Balanced() && road.bends == 0,"both valley options divide the map along the same straight route");
            if (!choice) ordinaryCenterline = road.centerline;
            else Check(road.centerline == ordinaryCenterline,"the local alternative preserves the planned highway centerline");
            const auto bridges = BridgeRepairSpans(finished);
            const auto spans = bridges.size();
            Check(spans == (seededRelay || blockedSlope ? 2u : 0u),
                "the route keeps its slopes, uses a seeded relay, or replaces a blocked slope");
            for (const auto& bridge : bridges)
                Check(map->protectedLandRouteCells_.count(bridge[0].center)
                    && map->protectedLandRouteCells_.count(bridge[1].center),"both relay decks are protected from bridge damage");
            const int hard = CheckScene(finished).HardErrors();
            Check(hard == 0,"both complete variants satisfy the same connections");
            std::printf("HIGHWAY-VALLEY-CHOICE seed=%u blocked-slope=%d bridges=%zu hard=%d\n",
                map->config_.mapRngSeed,blockedSlope,spans,hard);
        }
    }

    void HighwayTurnSpacing()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map, 317);
        LoadTheaterFixture(*map, 0);
        ForCells(*map, [](MapCell* cell, int, int) {
            cell->IsoTileTypeIndex = cell->Height = cell->Level = cell->SlopeIndex = 0;
            cell->OverlayTypeIndex = -1;
        });
        const auto blank = map->CaptureTerrainConnections();
        const auto stamp = [&](Snapshot& scene, int tile, int x, int y) {
            for (const auto& frame : scene.roadShapes.at(tile).frames) {
                auto& cell = scene.cells.at({x+frame.x,y+frame.y});
                cell.tile = tile;
                cell.sub = frame.sub;
            }
        };
        constexpr int x = 90, y = 90;
        const auto corner = [&](int eastLength, bool anotherRoad = false) {
            auto scene = blank;
            stamp(scene,map->pavedRoadsIndex_+9,x,y);
            for (int i = 1; i <= 10; ++i)
                stamp(scene,i == 10 ? map->pavedRoadEndsIndex_+1 : map->pavedRoadsIndex_+1,x,y-i);
            for (int i = 1; i <= eastLength; ++i)
                stamp(scene,i == eastLength ? map->pavedRoadEndsIndex_ : map->pavedRoadsIndex_,x+3+i,y);
            if (anotherRoad) for (int station = 60; station <= 110; ++station) {
                const int tile = station == 60 ? map->pavedRoadEndsIndex_+2
                    : station == 110 ? map->pavedRoadEndsIndex_ : map->pavedRoadsIndex_;
                stamp(scene,tile,station,y+30);
            }
            return CheckScene(scene);
        };
        const auto tooShort = corner(15);
        Check(tooShort.HardErrors() == 1 && tooShort.Count("highway_bend_spacing") == 1,
            "a native corner in a 29-cell highway fails the bend average");
        Check(corner(16).HardErrors() == 0,
            "a 30-cell one-bend highway passes even when both individual legs are shorter than 30 cells");
        const auto twoRoads = corner(15, true);
        Check(twoRoads.HardErrors() == 1 && twoRoads.Count("highway_bend_spacing") == 1,
            "a separate straight highway cannot make a short curved highway pass its bend average");

        auto branch = blank;
        stamp(branch,map->pavedRoadsIndex_+5,x,y);
        stamp(branch,map->pavedRoadEndsIndex_+2,x-1,y);
        stamp(branch,map->pavedRoadEndsIndex_,x+3,y);
        stamp(branch,map->pavedRoadEndsIndex_+3,x,y+3);
        Check(CheckScene(branch).HardErrors() == 0, "a T-junction can have three short arms without consuming a bend");
    }

    void NearbyHighwayEnds()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map, 317);
        LoadTheaterFixture(*map, 0);
        map->config_.highwayDensity = 100;
        const auto clear = [&] {
            ForCells(*map, [](MapCell* c, int, int) {
                c->IsoTileTypeIndex = c->Height = c->Level = c->SlopeIndex = 0;
                c->OverlayTypeIndex = -1;
            });
        };
        clear();
        const auto blank = map->CaptureTerrainConnections();
        const auto road = [&](bool alongX, int line, int first, int last) {
            for (int n = first; n <= last; ++n) {
                int tile = map->pavedRoadsIndex_+!alongX;
                if (n == first) tile = map->pavedRoadEndsIndex_+(alongX ? 2 : 1);
                else if (n == last) tile = map->pavedRoadEndsIndex_+(alongX ? 0 : 3);
                const XY origin = alongX ? XY{n,line-1} : XY{line-1,n};
                for (const auto& f : blank.roadShapes.at(tile).frames) {
                    auto* c = map->GetCellAt(origin.first+f.x,origin.second+f.y);
                    c->IsoTileTypeIndex = tile;
                    c->Height = static_cast<uint8_t>(f.sub);
                }
            }
        };
        const auto connected = [&] {
            const auto scene = map->CaptureTerrainConnections();
            const auto caps = std::count_if(scene.cells.begin(),scene.cells.end(),[&](const auto& entry) {
                const int tile = entry.second.tile;
                return !entry.second.sub && tile >= map->pavedRoadEndsIndex_ && tile < map->pavedRoadEndsIndex_+4;
            });
            return caps == 2 && !CheckScene(scene).HardErrors() && HighwaySpacingIssue(scene).code.empty();
        };

        // A selection just three lanes wide crosses an existing trunk. Its
        // original ends and both new ends must meet at one native junction.
        road(true,90,55,125);
        map->config_.editorSelection = {89,53,91,129};
        map->PlaceHighways();
        const auto crossed = map->CaptureTerrainConnections();
        Check(crossed.cells.at({90,90}).tile == map->pavedRoadsIndex_+2
            && crossed.cells.at({65,90}).tile == map->pavedRoadsIndex_
            && crossed.cells.at({90,72}).tile == map->pavedRoadsIndex_+1
            && crossed.cells.at({90,109}).tile == map->pavedRoadsIndex_+1
            && CheckScene(crossed).HardErrors() == 0,
            "a new highway crosses existing straight pavement at a complete native four-way intersection");
        map->config_.editorSelection = {};
        clear();
        road(true,90,55,80);
        road(true,90,90,115);
        map->JoinHighwayApproaches();
        Check(connected(), "independent collinear caps are replaced by complete paving");

        clear();
        road(true,90,30,80);
        road(true,90,95,145);
        // The overlay is impassable to pavement, but leaves land around both
        // sides. Two real end caps must join without overwriting the obstacle.
        for (int y=88; y<=92; ++y) for (int x=85; x<=90; ++x)
            map->GetCellAt(x,y)->OverlayTypeIndex = 0;
        map->JoinHighwayApproaches();
        const auto bypass = map->CaptureTerrainConnections();
        Check(connected() && bypass.cells.at({87,90}).overlay == 0,
            "collinear caps bypass an impassable overlay using native turns");

        clear();
        road(true,88,55,80);
        road(false,85,50,83);
        map->JoinHighwayApproaches();
        Check(connected(), "perpendicular caps join through a native elbow");

        clear();
        road(true,80,50,84);
        road(true,86,93,127);
        map->JoinHighwayApproaches();
        Check(connected(), "offset caps join through two complete native turns");

        clear();
        road(true,93,88,120);
        road(false,88,95,120);
        map->JoinHighwayApproaches();
        auto joined = map->CaptureTerrainConnections();
        Check(connected() && joined.cells.at({88,93}).tile == map->pavedRoadsIndex_+13,
            "a two-step cap beside another cap leaves room for the junction by shortening one approach");

        clear();
        road(false,85,55,89);
        road(true,90,87,117);
        road(false,88,92,122);
        const int originalTurn = map->pavedRoadsIndex_+9;
        for (const auto& frame : blank.roadShapes.at(originalTurn).frames) {
            auto* cell = map->GetCellAt(84+frame.x,89+frame.y);
            cell->IsoTileTypeIndex = originalTurn;
            cell->Height = static_cast<uint8_t>(frame.sub);
        }
        const auto before = map->CaptureTerrainConnections();
        Check(!CheckScene(before).HardErrors() && LandTravelDistance(before,{{88,92}},{{88,90}},{},9) == 2,
            "the cap can reach the nearby through road, with the elbow occupying its first junction footprint");
        map->JoinHighwayApproaches();
        joined = map->CaptureTerrainConnections();
        Check(!CheckScene(joined).HardErrors() && HighwaySpacingIssue(joined).code.empty()
            && joined.cells.at({85,90}).tile == originalTurn && joined.cells.at({88,92}).tile != map->pavedRoadEndsIndex_+1
            && std::any_of(joined.cells.begin(),joined.cells.end(),[&](const auto& entry) {
                return entry.first.second == 90 && entry.second.tile == map->pavedRoadsIndex_+5;
            }), "a near cap reaches a shifted tee without cutting any frame out of the original elbow");

        clear();
        road(true,90,86,125);
        road(false,90,92,125);
        const auto stamp = [&](int tile,XY origin) {
            for (const auto& frame : blank.roadShapes.at(tile).frames) {
                auto* cell = map->GetCellAt(origin.first+frame.x,origin.second+frame.y);
                cell->IsoTileTypeIndex = tile;
                cell->Height = static_cast<uint8_t>(frame.sub);
            }
        };
        stamp(map->pavedRoadsIndex_,{86,89});
        stamp(map->pavedRoadsIndex_+1,{89,92});
        stamp(map->pavedRoadsIndex_+5,{89,89});
        const auto withSpur = map->CaptureTerrainConnections();
        const auto spurs = ShortHighwaySideRoads(withSpur,ShortHighwayBranchLimit(withSpur));
        Check(spurs.size() == 1 && spurs.front().approach.size() == 4 && spurs.front().junction == XY{90,90},
            "a short branch ending in a straight TMP is found through reciprocal pavement ports");
        {
            RandomMapGenerator::RegionalLayoutDraft draft(*map);
            RandomMapGenerator::RegionalContourPlan contours;
            map->FinalizeHighwayLayout(&contours);
            const auto prepared = map->CaptureRegionalHighwayDraft(contours);
            draft.SelectDraft(false);
            Check(prepared.cells.at({86,90}).tile == 0
                && map->GetCellAt(86,90)->IsoTileTypeIndex == withSpur.cells.at({86,90}).tile,
                "short branches change on the working draft before the public terrain handoff");
            draft.SelectDraft(true);
            map->FreezeRegionalHighwayPlan(contours);
            Check(!std::binary_search(map->frozenHighwayPaving_.begin(),map->frozenHighwayPaving_.end(),XY{86,90}),
                "the frozen road plan excludes a pruned branch");
            XY conflict;
            Check(draft.PrepareOrdinaryContours(contours,conflict),"pruning keeps the remaining contour plan compatible");
            map->PublishRegionalContourFrames(contours);
            draft.PublishTerrain();
        }
        joined = map->CaptureTerrainConnections();
        Check(connected() && joined.cells.at({86,90}).tile == 0 && joined.cells.at({90,90}).tile == map->pavedRoadsIndex_+13,
            "retracting a short branch changes the tee to a native elbow on the surviving arms");

        clear();
        road(false,90,65,135);
        const int local = ShortHighwayBranchLimit(blank);
        const int close = 95 + local;
        const int west = 90 - local/2 - 1;
        stamp(map->pavedRoadsIndex_+6,{89,94});
        stamp(map->pavedRoadsIndex_+6,{89,close-1});
        stamp(map->pavedRoadsIndex_+13,{west-1,94});
        stamp(map->pavedRoadsIndex_+9,{west-1,close-1});
        for (int y = 98; y <= close-2; ++y) stamp(map->pavedRoadsIndex_+1,{west-1,y});
        for (int x = west+2; x <= 88; ++x) stamp(map->pavedRoadsIndex_,{x,94});
        for (int x = west+3; x <= 88; ++x) stamp(map->pavedRoadsIndex_,{x,close-1});
        const auto withDetour = map->CaptureTerrainConnections();
        const auto loops = ShortHighwayLoopArms(withDetour);
        const auto detourProof = CheckScene(withDetour);
        const bool legalDetourPorts = std::none_of(detourProof.issues.begin(),detourProof.issues.end(),[](const Issue& issue) {
            return issue.hard && issue.code != "highway_bend_spacing";
        });
        Check(legalDetourPorts && !loops.empty() && loops.front().perimeter > 2*local,
            "a local bypass is redundant when a short direct road joins the same junctions");
        map->FinalizeHighwayLayout();
        joined = map->CaptureTerrainConnections();
        Check(connected() && ShortHighwayLoopArms(joined).empty() && joined.cells.at({90,95}).tile == map->pavedRoadsIndex_+1,
            "the redundant bypass is removed and its short direct link remains paved");

        clear();
        road(true,90,55,80);
        road(true,90,90,115);
        map->startingPoints_ = {{0,{85,90}}};
        map->startingAreas_.resize(1);
        map->startAreaMask_.assign(map->GetWorkCellCount(),0);
        for (int y=81; y<=100; ++y) for (int x=76; x<=95; ++x) {
            map->startingAreas_[0].emplace_back(x,y);
            map->startAreaMask_[x+map->size_.workSide*y] = 1;
        }
        map->JoinHighwayApproaches();
        const auto moved = map->startingPoints_.front().coords;
        Check(connected() && moved.Y != 90 && map->startingAreas_[0].size() == 400
            && map->waypoints_[0].X == moved.X && map->waypoints_[0].Y == moved.Y
            && map->HasClearStartingFootprint(map->CaptureTerrainConnections(),{},moved,nullptr,1),
            "a link preserves the 400-cell base and moves its building apron and waypoint together");
    }

    void HighwayCrestSpacing()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map, 317);
        LoadTheaterFixture(*map, 0);
        auto blank = map->CaptureTerrainConnections();
        blank.cells.clear();
        for (bool alongX : {true, false}) {
            const auto profile = [&](std::initializer_list<std::pair<int, int>> rows) {
                auto scene = blank;
                int x = 90, y = 90;
                for (const auto& row : rows) {
                    const int slope = row.first, level = row.second;
                    const int tile = slope ? map->pavedRoadSlopesIndex_ + slope - 1 : map->pavedRoadsIndex_ + !alongX;
                    for (const auto& frame : scene.roadShapes.at(tile).frames)
                        scene.cells.emplace(XY{x+frame.x,y+frame.y}, Cell{tile,frame.sub,level+frame.z,frame.ramp});
                    x += alongX;
                    y += !alongX;
                }
                return CheckScene(scene);
            };
            const int up = alongX ? 1 : 2, down = up + 2;
            const auto sharp = profile({{up,4},{down,4}});
            Check(sharp.HardErrors() == 1 && sharp.Count("highway_sharp_crest") == 1,
                "a paved crest whose two slopes share the upper seam is rejected once");
            const auto dip = profile({{down,4},{up,4}});
            Check(dip.HardErrors() == 1 && dip.Count("highway_sharp_dip") == 1,
                "a paved dip whose two slopes share the lower seam is rejected once");
            Check(profile({{up,4},{0,5},{down,4}}).HardErrors() == 0,
                "one complete flat row separates the slopes at the top");
            Check(profile({{down,4},{0,4},{up,4}}).HardErrors() == 0,
                "one complete flat row separates the slopes at the bottom");
            Check(profile({{up,4},{up,5}}).HardErrors() == 0
                && profile({{down,5},{down,4}}).HardErrors() == 0,
                "adjacent native rows may continue climbing or descending");
        }
    }

    void HighwayMapPartition()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map, 317);
        LoadTheaterFixture(*map, 0);
        auto scene = map->CaptureTerrainConnections();
        scene.mapWidth = 80;
        scene.mapHeight = 120;
        scene.cells.clear();
        const auto straight = [&](int line, bool graded = false) {
            auto road = scene;
            for (int station = 1; station < 200; ++station) {
                const bool slope = graded && station >= 98 && station < 102;
                const int tile = slope ? map->pavedRoadSlopesIndex_ : map->pavedRoadsIndex_;
                const int level = 4 + (graded ? std::clamp(station-98,0,4) : 0);
                for (const auto& frame : road.roadShapes.at(tile).frames) {
                    const XY at{station+frame.x,line-1+frame.y};
                    if (!OutsideMap(road,at))
                        road.cells.emplace(at,Cell{tile,frame.sub,level+frame.z,frame.ramp});
                }
            }
            return road;
        };
        auto through = straight(100);
        const auto measured = FindBalancedHighway(through);
        Check(measured.Balanced() && measured.bends == 0
            && measured.smaller+measured.larger+measured.centerline.size() == 19080,
            "the native pavement divides the entire 80x120 diamond into two measured areas");
        Check(!FindBalancedHighway(straight(48)).Balanced(),
            "paving between two edges can still leave one side below thirty percent");
        Check(!FindBalancedHighway(through,true).Balanced(),
            "a flat road counts for the area check only");
        Check(HighwayNetworks(through).size() == 1,"native road rows form one playable network");
        auto independent = through;
        for (const auto& entry : straight(123).cells) independent.cells.insert(entry);
        Check(HighwayNetworks(independent).size() == 2 && FindBalancedHighway(independent).Balanced(),
            "a second independent road remains disconnected even with a balanced trunk");
        const auto parallel = [&](int line) {
            auto roads = through;
            for (const auto& entry : straight(line).cells) roads.cells.insert(entry);
            return HighwaySpacingIssue(roads);
        };
        const auto crowded = parallel(122);
        Check(crowded.code == "highway_parallel_spacing" && crowded.expected == 20 && crowded.actual == 19,
            "nineteen clear cells between the two three-lane highways are too close");
        Check(parallel(123).code.empty(), "parallel highways fit at exactly twenty clear cells");
        auto cliff = straight(100,true);
        Check(!FindBalancedHighway(cliff,true).Balanced(),
            "a grade without a native cliff shoulder does not prove a crossing");
        const int cliffTile = map->shoreTileIndex_ + 17;
        for (const auto& frame : cliff.shapes.at(cliffTile).frames)
            cliff.cells.emplace(XY{99+frame.x,104+frame.y},Cell{cliffTile,frame.sub,4+frame.z,frame.ramp});
        const auto raised = FindBalancedHighway(cliff,true);
        Check(raised.Balanced() && raised.cliffRise == 4,
            "the same native through road must climb a full cliff rise");
        through.cells.at({100,99}) = Cell{0,0,4};
        Check(!FindBalancedHighway(through).Balanced(),
            "a partial native row cannot be counted as a through road");

        scene.mapWidth = scene.mapHeight = 200;
        const std::array<XY,10> turnPoints{{{201,2},{201,40},{213,40},{213,110},{203,110},
            {203,180},{192,180},{192,280},{201,280},{201,399}}};
        std::vector<XY> centerline{turnPoints.front()};
        for (size_t i = 1; i < turnPoints.size(); ++i) {
            const auto [x,y] = turnPoints[i];
            auto [currentX,currentY] = centerline.back();
            const int dx = (x > currentX)-(x < currentX), dy = (y > currentY)-(y < currentY);
            while (currentX != x || currentY != y) {
                currentX += dx;
                currentY += dy;
                centerline.emplace_back(currentX,currentY);
            }
        }
        const auto longDivision = MeasureHighwayDivision(scene,centerline,8);
        Check(longDivision.Balanced() && longDivision.bends == 8
            && longDivision.smaller+longDivision.larger+centerline.size() == 79800,
            "eight spaced bends still divide the full 200x200 diamond into valid areas");
    }

    void DirtRoadReference()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,317);LoadTheaterFixture(*map,0);
        ForCells(*map,[](MapCell*c,int,int){c->Level=0;c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;});
        std::ifstream file("MapGenerator/Tests/Fixtures/DirtRoads/endcaps.txt");
        int x,y,slot,z,count=0;
        while(file>>x>>y>>slot>>z) {
            const int tile=map->dirtRoadStraightIndex_+slot-1;const auto*a=map->TileCellAttrAt(tile,0);
            Check(a && a->cellsInX>0,"actual road-end TMP metadata is available");if(!a)continue;
            for(int sub=0;sub<a->cellsInX*a->cellsInY;++sub) {
                const auto*f=map->TileCellAttrAt(tile,sub);if(!f || !f->hasFrame)continue;
                auto*c=map->GetCellAt(x+sub%a->cellsInX,y+sub/a->cellsInX);
                Check(c && !map->IsDirtRoadTile(c),"user reference has no overlapping effective road frames");
                if(c){c->IsoTileTypeIndex=tile;c->Height=static_cast<uint8_t>(sub);c->Level=z+f->heightOffset;c->SlopeIndex=f->rampType;}
            }
            ++count;
        }
        Check(count==48,"all twenty-four end-cap pairings are frozen from the original user map");
        auto audit=map->AuditTerrainConnections();
        // Each teaching example intentionally leaves the other end of its
        // ordinary straight stub open. All cap ports must still have mates.
        std::set<std::pair<int,int>> capPorts;
        const auto reference=map->CaptureTerrainConnections();
        for(const auto& e:reference.cells) {
            const auto found=reference.roadShapes.find(e.second.tile);if(found==reference.roadShapes.end() || found->second.ports.size()!=1)continue;
            const auto& s=found->second;
            for(const auto& f:s.frames)if(f.sub==e.second.sub)
                capPorts.emplace(e.first.first-f.x+s.ports[0].x,e.first.second-f.y+s.ports[0].y);
        }
        Check(capPorts.size()==24 && audit.HardErrors()==24 && audit.Count("road_port")==24,"the reference contains exactly its twenty-four intentionally open ordinary-road stubs");
        for(const auto& issue:audit.issues)Check(!capPorts.count({issue.x,issue.y}),"all twenty-four cap interfaces exactly match the user's reference");
        auto scene=map->CaptureTerrainConnections();
        for(auto& e:scene.cells)if(scene.roadShapes.count(e.second.tile)){e.second.tile=0;e.second.sub=0;break;}
        auto broken=MapGenConnections::Check(scene);
        Check(broken.Count("road_incomplete")>0 || broken.Count("road_port")>0,"the independent checker rejects a damaged road image");
        std::printf("ROAD-REFERENCE placements=%d hard=%d counterexample=%d\n",count,audit.HardErrors(),broken.HardErrors());
    }

    void DirtRoadJunctions()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,317);LoadTheaterFixture(*map,0);
        ForCells(*map,[](MapCell*c,int,int){c->Level=0;c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;});
        std::ifstream file("MapGenerator/Tests/Fixtures/DirtRoads/junctions.txt");
        const int bases[]={map->dirtRoadCurveIndex_,map->dirtRoadStraightIndex_,map->dirtRoadJunctionIndex_,map->dirtRoadSlopesIndex_};
        int x,y,group,slot,z,count=0,junctions=0;
        while(file>>x>>y>>group>>slot>>z) {
            const int tile=bases[group]+slot-1;const auto*a=map->TileCellAttrAt(tile,0);
            Check(a && a->cellsInX>0,"native junction reference TMP is available");if(!a)continue;
            for(int sub=0;sub<a->cellsInX*a->cellsInY;++sub) {
                const auto*f=map->TileCellAttrAt(tile,sub);if(!f || !f->hasFrame)continue;
                auto*c=map->GetCellAt(x+sub%a->cellsInX,y+sub/a->cellsInX);
                Check(c && !map->IsDirtRoadTile(c),"junction examples have no overlapping effective frames");
                if(c){c->IsoTileTypeIndex=tile;c->Height=static_cast<uint8_t>(sub);c->Level=z+f->heightOffset;c->SlopeIndex=f->rampType;}
            }
            ++count;junctions+=group==2;
        }
        const auto scene=map->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);
        std::set<std::pair<int,int>> junctionPorts;
        for(const auto&e:scene.cells) {
            const auto shape=scene.roadShapes.find(e.second.tile);if(shape==scene.roadShapes.end() || shape->second.ports.size()<3)continue;
            for(const auto&f:shape->second.frames)if(f.sub==e.second.sub)for(const auto&p:shape->second.ports)
                junctionPorts.emplace(e.first.first-f.x+p.x,e.first.second-f.y+p.y);
        }
        Check(count==46 && junctions==11,"all eleven user junction examples and their thirty-five straight stubs are frozen");
        Check(audit.HardErrors()==35 && audit.Count("road_port")==35,"only the deliberately open outer ends of the junction teaching examples are rejected");
        for(const auto&issue:audit.issues)Check(!junctionPorts.count({issue.x,issue.y}),"every branch interface exactly matches the user's teaching map");
        auto broken=scene;
        for(auto&e:broken.cells)if(e.second.tile>=map->dirtRoadJunctionIndex_ && e.second.tile<map->dirtRoadJunctionIndex_+11){e.second.tile=0;e.second.sub=0;break;}
        Check(MapGenConnections::Check(broken).Count("road_incomplete")>0,"the checker rejects a junction with one effective cell overwritten");
        std::printf("ROAD-JUNCTIONS examples=%d placements=%d intentional-open=%d hard=%d\n",junctions,count,35,audit.HardErrors());
    }

    struct RoadStats {int images=0,junctions=0,components=0,largest=0,longest=0,crowded=0,shortComponents=0,parallelClose=0,nearbyComponents=0,peakCells=0,repeatMax=0,repeatWindows=0;};
    RoadStats InspectRoadNetwork(RandomMapGenerator& map)
    {
        const auto scene=map.CaptureTerrainConnections();
        using Key=std::tuple<int,int,int,int>;
        struct Image {int x,y,z;const MapGenConnections::Shape* art;};std::vector<Image> images;
        std::set<Key> seen;std::map<Key,std::pair<int,int>> ports;
        for(const auto&e:scene.cells) {
            const auto shape=scene.roadShapes.find(e.second.tile);if(shape==scene.roadShapes.end())continue;
            for(const auto& f:shape->second.frames)if(f.sub==e.second.sub) {
                const int x=e.first.first-f.x,y=e.first.second-f.y,z=e.second.level-f.z;
                if(seen.emplace(x,y,e.second.tile,z).second)images.push_back({x,y,z,&shape->second});break;
            }
        }
        std::vector<int> parent(images.size());for(size_t i=0;i<parent.size();++i)parent[i]=static_cast<int>(i);
        const auto root=[&](int id){while(parent[id]!=id)id=parent[id];return id;};
        for(size_t i=0;i<images.size();++i)for(size_t p=0;p<images[i].art->ports.size();++p) {
            const auto&a=images[i];const auto&v=a.art->ports[p];ports[{a.x+v.x,a.y+v.y,v.dir,a.z+v.datum}]={static_cast<int>(i),static_cast<int>(p)};
        }
        const auto next=[&](int id,int p) {
            const auto&a=images[id];const auto&v=a.art->ports[p];
            const auto found=ports.find({a.x+v.x+MapGenRoads::DX[v.dir],a.y+v.y+MapGenRoads::DY[v.dir],(v.dir+4)%8,a.z+v.datum});
            return found==ports.end()?std::make_pair(-1,-1):found->second;
        };
        for(size_t i=0;i<images.size();++i)for(size_t p=0;p<images[i].art->ports.size();++p) {
            const auto mate=next(static_cast<int>(i),static_cast<int>(p));if(mate.first>=0)parent[root(static_cast<int>(i))]=root(mate.first);
        }
        RoadStats out;out.images=static_cast<int>(images.size());std::map<int,int> counts;
        for(size_t i=0;i<images.size();++i){++counts[root(static_cast<int>(i))];out.junctions+=images[i].art->ports.size()>2;}
        out.components=static_cast<int>(counts.size());for(const auto&e:counts)out.largest=(std::max)(out.largest,e.second);
        std::map<int,std::array<int,4>> bounds;
        std::vector<std::pair<int,int>> junctionCells;
        for(size_t i=0;i<images.size();++i)for(const auto&f:images[i].art->frames) {
            const int x=images[i].x+f.x,y=images[i].y+f.y,r=root(static_cast<int>(i));const auto found=bounds.find(r);
            if(found==bounds.end())bounds[r]={x,y,x,y};else{auto&b=found->second;b[0]=(std::min)(b[0],x);b[1]=(std::min)(b[1],y);b[2]=(std::max)(b[2],x);b[3]=(std::max)(b[3],y);}
            if(images[i].art->ports.size()>2)junctionCells.emplace_back(x,y);
        }
        for(const auto&e:bounds)out.shortComponents+=(std::max)(e.second[2]-e.second[0],e.second[3]-e.second[1])<18;
        for(size_t i=0;i<images.size();++i) {
            const auto&a=images[i];if(a.art->ports.size()!=2 || a.art->ports[0].dir!=(a.art->ports[1].dir+4)%8)continue;
            std::set<int> nearby{static_cast<int>(i)};std::vector<std::pair<int,int>> queue{{static_cast<int>(i),0}};
            for(size_t q=0;q<queue.size();++q)if(queue[q].second<4)for(size_t p=0;p<images[queue[q].first].art->ports.size();++p) {
                const auto n=next(queue[q].first,static_cast<int>(p));if(n.first>=0 && nearby.insert(n.first).second)queue.push_back({n.first,queue[q].second+1});
            }
            for(size_t j=i+1;j<images.size();++j) {
                const auto&b=images[j];if(nearby.count(static_cast<int>(j)) || b.art->ports.size()!=2
                    || b.art->ports[0].dir!=(b.art->ports[1].dir+4)%8 || a.art->ports[0].dir%4!=b.art->ports[0].dir%4
                    || std::abs(a.x-b.x)>10 || std::abs(a.y-b.y)>10)continue;
                bool crowded=false,parallel=false;
                for(const auto&f:a.art->frames)for(const auto&g:b.art->frames) {
                    const int x=a.x+f.x,y=a.y+f.y,xx=b.x+g.x,yy=b.y+g.y;
                    const int gap=(std::max)(std::abs(x-xx),std::abs(y-yy));
                    if(gap>=6 || std::abs(a.z+f.z-b.z-g.z)>1)continue;
                    bool joining=false;for(const auto& p:junctionCells)
                        if((std::max)(std::abs(x-p.first),std::abs(y-p.second))<=4 && (std::max)(std::abs(xx-p.first),std::abs(yy-p.second))<=4){joining=true;break;}
                    if(!joining){crowded|=gap<3;parallel=true;}
                }
                out.crowded+=crowded;
                out.parallelClose+=parallel;
            }
        }
        for(size_t i=0;i<images.size();++i)for(int input=0;input<2;++input) {
            int id=static_cast<int>(i),in=input,length=0,direction=-1;std::set<int> walked;
            while(id>=0 && images[id].art->ports.size()==2 && walked.insert(id).second) {
                const auto&a=images[id].art->ports[in];const auto&b=images[id].art->ports[in^1];
                if(a.dir!=(b.dir+4)%8 || (direction>=0 && direction!=b.dir))break;
                direction=b.dir;length+=(std::max)(std::abs(b.x-a.x+MapGenRoads::DX[b.dir]),std::abs(b.y-a.y+MapGenRoads::DY[b.dir]));
                out.longest=(std::max)(out.longest,length);const auto mate=next(id,in^1);id=mate.first;in=mate.second;
            }
        }
        for(size_t i=0;i<images.size();++i)for(int input=0;input<2;++input) {
            int id=static_cast<int>(i),in=input,travel=0;std::set<int> walked;std::map<int,int> counts;bool repeating=false;
            while(id>=0 && images[id].art->ports.size()==2 && travel<=16 && walked.insert(id).second) {
                const auto& image=images[id];const auto&a=image.art->ports[in];const auto&b=image.art->ports[in^1];
                if(image.art->tile<map.dirtRoadSlopesIndex_ || image.art->tile>=map.dirtRoadSlopesIndex_+8) {
                    const int count=++counts[image.art->tile];out.repeatMax=(std::max)(out.repeatMax,count);repeating|=count>3;
                }
                travel+=(std::max)(std::abs(b.x-a.x+MapGenRoads::DX[b.dir]),std::abs(b.y-a.y+MapGenRoads::DY[b.dir]));
                const auto mate=next(id,in^1);id=mate.first;in=mate.second;
            }
            out.repeatWindows+=repeating;
        }
        std::map<std::pair<int,int>,std::pair<int,int>> roadCells;std::set<std::pair<int,int>> nearPairs;
        for(size_t i=0;i<images.size();++i)for(const auto&f:images[i].art->frames)
            roadCells[{images[i].x+f.x,images[i].y+f.y}]={root(static_cast<int>(i)),images[i].z+f.z};
        for(const auto&e:roadCells) {
            int local=0;
            for(int yy=-6;yy<=6;++yy)for(int xx=-6;xx<=6;++xx) {
                const auto n=roadCells.find({e.first.first+xx,e.first.second+yy});
                if(n==roadCells.end() || std::abs(n->second.second-e.second.second)>1)continue;++local;
                if(n->second.first!=e.second.first)nearPairs.emplace((std::min)(n->second.first,e.second.first),(std::max)(n->second.first,e.second.first));
            }
            out.peakCells=(std::max)(out.peakCells,local);
        }
        out.nearbyComponents=static_cast<int>(nearPairs.size());return out;
    }

    void DirtRoadNetworkRelief()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,317);LoadTheaterFixture(*map,0);map->baseLevel_=4;
        const int cx=map->size_.mapWidth,cy=map->size_.mapHeight;
        ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=4;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=0;});
        for(int offset:{-20,0,20})Check(map->BuildDirtTrail({static_cast<int16_t>(cx-26),static_cast<int16_t>(cy+offset)},
            {static_cast<int16_t>(cx+26),static_cast<int16_t>(cy+offset)}),"synthetic network starts with three independent winding paths");
        const auto before=InspectRoadNetwork(*map);map->ConnectDirtRoadNetwork();const auto after=InspectRoadNetwork(*map);
        Check(before.components==3 && after.components==1,"direct joins and meaningful junctions join the independent tracks into one network");
        Check(after.longest<=9 && after.crowded==0,"real straight road reach stays within nine cells and distant road sections keep apart");
        Check(map->AuditTerrainConnections().HardErrors()==0,"all junction arms, ground surfaces and effective footprints agree");
        std::vector<std::pair<MapCell*,MapCell>> saved;ForCells(*map,[&](MapCell*c,int,int){saved.push_back({c,*c});});
        for(int density:{0,50,100}) {
            for(const auto&v:saved)*v.first=v.second;
            map->hillFlatLevels_.clear();map->startHillFlats_.clear();map->config_.slopeDensity=density;
            map->GenerateOrganicHills();int slopes=0,low=100,high=-1,moved=0;
            for(const auto&v:saved)if(map->IsDirtRoadTile(&v.second)) {
                Check(map->IsDirtRoadTile(v.first),"the relief solve retains every planned road cell");
                slopes+=v.first->SlopeIndex>0;low=(std::min)(low,static_cast<int>(v.first->Level));high=(std::max)(high,static_cast<int>(v.first->Level));
                moved+=v.first->Level!=v.second.Level;
            }
            const auto audit=map->AuditTerrainConnections();
            if(audit.HardErrors())std::printf("ROAD-RELIEF-AUDIT %s\n",audit.Json().c_str());
            Check(audit.HardErrors()==0,"road relief retains exact ports, native slope shapes and every shared ground vertex");
            if(!density)Check(!slopes && !moved,"zero slope density adds no road relief");
            else Check(slopes>0 && high>low && moved>0,"roads follow genuine changing elevation through native cardinal road slopes");
            const char* quality=std::getenv("RMG_ROAD_QA");
            const auto directory=quality?std::filesystem::path(quality):rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Release/RoadNetworkQA";
            std::filesystem::create_directories(directory);const auto prefix=directory/("road-network-s"+std::to_string(density));
            std::ofstream(prefix.string()+".json")<<audit.Json();WriteConnectionState(*map,prefix.string()+".state");
            std::ofstream dump(prefix.string()+".txt");ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            std::printf("ROAD-NETWORK density=%d components=%d/%d junctions=%d longest=%d slopes=%d heights=%d/%d moved=%d hard=%d\n",
                density,before.components,after.components,after.junctions,after.longest,slopes,low,high,moved,audit.HardErrors());
        }
    }

    void DirtRoadNeighborhoods()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,317);LoadTheaterFixture(*map,0);map->baseLevel_=4;
        ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=4;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=0;});
        const auto stamp=[&](int tile,int x,int y) {
            const auto*a=map->TileCellAttrAt(tile,0);Check(a && a->cellsInX>0,"close-road native tile metadata exists");if(!a)return;
            for(int sub=0;sub<a->cellsInX*a->cellsInY;++sub) {
                const auto*f=map->TileCellAttrAt(tile,sub);if(!f || !f->hasFrame)continue;
                auto*c=map->GetCellAt(x+sub%a->cellsInX,y+sub/a->cellsInX);Check(c && !map->IsDirtRoadTile(c),"the close-road fixture has no overlapping effective cells");
                if(c){c->IsoTileTypeIndex=tile;c->Height=static_cast<uint8_t>(sub);c->Level=4;c->SlopeIndex=0;}
            }
        };
        const int x=map->size_.mapWidth-20,y=map->size_.mapHeight-4;
        for(int shift:{0,6}) {
            stamp(map->dirtRoadStraightIndex_+27,x-3,y+shift);
            for(int u=0;u<30;++u)stamp(map->dirtRoadStraightIndex_+22,x+u,y+shift);
            stamp(map->dirtRoadStraightIndex_+24,x+30,y+shift);
        }
        WriteConnectionState(*map,"MapGenerator/Release/LocalTrailDetailQA/close-roads-before.state");
        const auto before=InspectRoadNetwork(*map);Check(map->AuditTerrainConnections().HardErrors()==0,"both near parallel routes start as complete native road images");
        const auto random=map->RNG();map->ConnectDirtRoadNetwork(false);auto actual=map->RNG(),expected=random;
        const auto after=InspectRoadNetwork(*map);const auto audit=map->AuditTerrainConnections();
        WriteConnectionState(*map,"MapGenerator/Release/LocalTrailDetailQA/close-roads.state");std::ofstream("MapGenerator/Release/LocalTrailDetailQA/close-roads.json")<<audit.Json();
        Check(before.components==2 && after.components==1 && after.images<=before.images+12,"near parallel routes merge through a compact connection without extra coverage branches");
        Check(audit.HardErrors()==0 && actual.Next()==expected.Next(),"the close connection preserves actual ports, all effective cells and the main random stream");
        std::printf("ROAD-NEIGHBOR components=%d/%d images=%d/%d parallel=%d/%d peak=%d/%d hard=%d\n",before.components,after.components,before.images,after.images,before.parallelClose,after.parallelClose,before.peakCells,after.peakCells,audit.HardErrors());
    }

    void DirtRoadSparseCorner()
    {
        auto map=std::make_unique<RandomMapGenerator>();
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        auto cfg=Config(mix(1431897677u^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(1431897677u^0x243F6A88u));
        cfg.randomSeed=cfg.global.seed04C;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen road relief input initializes");LoadRampAttrs(*map);
        const auto directory=std::filesystem::path("MapGenerator/Tests/Fixtures/RoadNetwork");
        const int negative=ReplayConnectionState(*map,directory/"1431897677-rejected.state",true,true);
        Check(negative==1 && map->AuditTerrainConnections().Count("sparse_corner_plane")==1,"the exact rejected road solve fails the sparse corner's fixed plane constraint");
        const int before=ReplayConnectionState(*map,directory/"1431897677-before.state",true,true);
        Check(before==0,"the identical frozen road layout is valid before ordinary relief");
        const int baseBefore=map->baseLevel_;
        const int holeBefore=map->GetCellAt(128,185)->Level;
        Check(holeBefore==4,"the original C28 hole starts on its recorded lower plane");
        map->GenerateOrganicHills();const auto audit=map->AuditTerrainConnections();
        const auto* c=map->GetCellAt(128,185);
        // ReserveOrganicReliefDatum lifts all surfaces together when headroom
        // allows it. The hole must stay flat on the same structural plane.
        const int holeAfterDatumShift=holeBefore+map->baseLevel_-baseBefore;
        Check(audit.HardErrors()==0 && c->Level==holeAfterDatumShift && c->SlopeIndex==0,
            "the joint solve preserves the C28 hole's fixed plane and every road interface");
        std::printf("ROAD-SPARSE-REPLAY before=%d negative=%d after=%d level=%d\n",before,negative,audit.HardErrors(),c->Level);
    }

    void PublishedRoadHillInput(bool capture)
    {
        const auto fixtures=std::filesystem::path("MapGenerator/Tests/Fixtures/RoadNetworkPublished");
        for(uint32_t seed:{869380406u,901317u}) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();settings.MinTiberium=settings.MaxTiberium=1375;settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;
            cfg.landType=RmLandType::Inland;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.global.waterAmount=cfg.waterAmount=60;cfg.global.cliffDensity=100;cfg.connectivity=56;cfg.oreDensity=1;cfg.SetEditorControls(50,50,true);
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"published road hill input initializes");LoadRampAttrs(*map);
            if(!capture) {
                const int negative=ReplayConnectionState(*map,fixtures/(std::to_string(seed)+".state"),true,true);
                Check(negative>0 && map->AuditTerrainConnections().Count("road_cliff_plane")>0,"the independent checker rejects the actual published floating road beside the cliff");
            }
            const auto file=fixtures/(std::to_string(seed)+"-pre-hills.bin");
            if(capture && !std::filesystem::exists(file)) {
                map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->RefineConnectedTiles(false);map->AddDecorativeTerrain();map->CreateDirtRoads();
                std::ofstream out(file,std::ios::binary);const auto write=[&](const auto& v){out.write(reinterpret_cast<const char*>(&v),sizeof(v));};
                const auto bytes=[&](const auto& v){const uint32_t n=static_cast<uint32_t>(v.size());write(n);if(n)out.write(reinterpret_cast<const char*>(v.data()),n*sizeof(v[0]));};
                const uint32_t magic=0x52485031;write(magic);write(map->size_.workSide);write(map->baseLevel_);write(map->rng_);
                out.write(reinterpret_cast<const char*>(map->workCells_),map->size_.workSide*map->size_.workSide*sizeof(WorkCell));
                std::vector<MapCell> cells;ForCells(*map,[&](MapCell*c,int,int){cells.push_back(*c);});bytes(cells);bytes(map->decorativeTerrain_);bytes(map->startHillFlats_);bytes(map->hillFlatLevels_);bytes(map->startingPoints_);
                uint32_t n=static_cast<uint32_t>(map->terrainObjects_.size());write(n);for(const auto&o:map->terrainObjects_){write(o.coords);char name[64]={};strncpy_s(name,o.typeName,63);out.write(name,64);}
                n=static_cast<uint32_t>(map->structures_.size());write(n);for(const auto&o:map->structures_){write(o.coords);write(o.facing);write(o.purpose);char type[64]={},house[64]={};strncpy_s(type,o.typeName,63);strncpy_s(house,o.houseName,63);out.write(type,64);out.write(house,64);}
                Check(static_cast<bool>(out),"all original road hill inputs are frozen before changing the solver");
            }
            std::ifstream in(file,std::ios::binary);const auto read=[&](auto& v){in.read(reinterpret_cast<char*>(&v),sizeof(v));};
            const auto bytes=[&](auto& v){uint32_t n=0;read(n);v.resize(n);if(n)in.read(reinterpret_cast<char*>(v.data()),n*sizeof(v[0]));};
            uint32_t magic=0;int side=0;read(magic);read(side);read(map->baseLevel_);read(map->rng_);
            Check(magic==0x52485031 && side==map->size_.workSide,"published hill fixture layout matches");if(magic!=0x52485031 || side!=map->size_.workSide)continue;
            in.read(reinterpret_cast<char*>(map->workCells_),side*side*sizeof(WorkCell));std::vector<MapCell> cells;bytes(cells);for(const auto&c:cells)*map->GetCellAt(c.MapCoords&0xffff,static_cast<uint32_t>(c.MapCoords)>>16)=c;
            bytes(map->decorativeTerrain_);bytes(map->startHillFlats_);bytes(map->hillFlatLevels_);bytes(map->startingPoints_);
            uint32_t n=0;read(n);std::vector<std::string> names(n);map->terrainObjects_.clear();for(uint32_t i=0;i<n;++i){CellStruct at;char name[64]={};read(at);in.read(name,64);names[i]=name;map->terrainObjects_.emplace_back(at,names[i].c_str());}
            read(n);std::vector<std::string> types(n),houses(n);map->structures_.clear();for(uint32_t i=0;i<n;++i){CellStruct at;int facing;MapStructurePurpose purpose;char type[64]={},house[64]={};read(at);read(facing);read(purpose);in.read(type,64);in.read(house,64);types[i]=type;houses[i]=house;map->structures_.emplace_back(at,types[i].c_str(),houses[i].c_str(),facing,purpose);}
            Check(static_cast<bool>(in),"published road solve replays the exact cells, work state, objects and clearings");
            map->GenerateOrganicHills();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            int changed=0;std::ifstream old(fixtures/(std::to_string(seed)+".txt"));int x,y,t,sub,z,slope;
            while(old>>x>>y>>t>>sub>>z>>slope){const auto*c=map->GetCellAt(x,y);changed+=!c || std::tie(c->IsoTileTypeIndex,c->Height,c->Level,c->SlopeIndex)!=std::tie(t,sub,z,slope);}
            if(capture)Check(changed==0,"capture reproduces every cell of the user's published screenshot layout");
            else Check(map->AuditTerrainConnections().HardErrors()==0,"the exact published hill input now passes every road and cliff surface constraint");
            if(!capture) {
                const auto directory=std::filesystem::path("MapGenerator/Release/RoadNetworkRefinementQA/Replay");std::filesystem::create_directories(directory);
                WriteConnectionState(*map,directory/(std::to_string(seed)+".state"));std::ofstream dump(directory/(std::to_string(seed)+".txt"));
                ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            }
            std::printf("ROAD-PUBLISHED-REPLAY seed=%u capture=%d changed=%d hard=%d\n",seed,capture,changed,map->AuditTerrainConnections().HardErrors());
        }
    }

    void PublishedRoadHillReplay() {PublishedRoadHillInput(false);}

    void DirtRoadSlopes()
    {
        for(int slope=0;slope<=4;++slope) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,317+slope);LoadTheaterFixture(*map,0);
            const int cx=map->size_.mapWidth,cy=map->size_.mapHeight;
            const bool horizontal=slope==0 || slope==1 || slope==3;
            ForCells(*map,[&](MapCell*c,int x,int y){
                const int p=horizontal?x-cx:y-cy;
                c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;c->Level=4;
                if(slope && p==0){c->IsoTileTypeIndex=map->rampBaseIndex_+slope-1;c->SlopeIndex=static_cast<uint8_t>(slope);}
                if(slope && ((slope<=2 && p>0) || (slope>=3 && p<0)))c->Level=5;
            });
            std::vector<std::pair<int,int>> surface;
            ForCells(*map,[&](MapCell*c,int,int){surface.emplace_back(c->Level,c->SlopeIndex);});
            const auto start=CellStruct{static_cast<int16_t>(cx-(horizontal?18:0)),static_cast<int16_t>(cy-(horizontal?0:18))};
            const auto end=CellStruct{static_cast<int16_t>(cx+(horizontal?18:0)),static_cast<int16_t>(cy+(horizontal?0:18))};
            Check(map->BuildDirtTrail(start,end,{static_cast<int16_t>(cx),static_cast<int16_t>(cy)}),"tile-graph search crosses flat ground and each of the four real slope orientations");
            size_t k=0;int roads=0,roadSlopes=0;
            ForCells(*map,[&](MapCell*c,int,int){Check(surface[k++]==std::make_pair(static_cast<int>(c->Level),static_cast<int>(c->SlopeIndex)),"roads preserve all actual ground vertices");if(map->IsDirtRoadTile(c)){++roads;roadSlopes+=c->SlopeIndex!=0;}});
            const auto audit=map->AuditTerrainConnections();
            Check(roads>20 && (!slope || roadSlopes>=2),"successful trails contain real slope road art when crossing a slope");
            if(audit.HardErrors())std::printf("ROAD-SLOPE-AUDIT %s\n",audit.Json().c_str());
            Check(audit.HardErrors()==0,"road TMP images, all eight-way ports and ground vertices pass the full checker");
            std::ofstream dump("MapGenerator/Release/TrailsContourOreQA/road-slope-"+std::to_string(slope)+".txt");
            ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            std::printf("ROAD-SLOPE type=%d cells=%d slope-cells=%d hard=%d\n",slope,roads,roadSlopes,audit.HardErrors());
        }
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,317);LoadTheaterFixture(*map,0);
        const int x=map->size_.mapWidth,y=map->size_.mapHeight;
        ForCells(*map,[&](MapCell*c,int xx,int){c->Level=4;c->SlopeIndex=0;c->Height=0;c->IsoTileTypeIndex=xx>=x-2 && xx<=x+2?map->waterTileIndex_+8:0;});
        const auto before=Fingerprint(*map);auto random=map->RNG();
        Check(!map->BuildDirtTrail({static_cast<int16_t>(x-18),static_cast<int16_t>(y)},{static_cast<int16_t>(x+18),static_cast<int16_t>(y)},{static_cast<int16_t>(x),static_cast<int16_t>(y)}),"a trail cannot cross unbridged water");
        auto after=map->RNG();Check(Fingerprint(*map)==before && random.Next()==after.Next(),"failed road search leaves the entire terrain and random stream unchanged");
    }

    void HighBridgeObjectClearance()
    {
        using namespace MapGenConnections;
        Snapshot openDeck;
        for (int y = 16; y <= 24; ++y)
            for (int x = 16; x <= 24; ++x)
                openDeck.cells[{x, y}] = {};
        const XY center{20, 20}, offset{18, 18};
        for (bool alongX : {false, true}) {
            auto deck = openDeck;
            Check(StageElevatedDeck(deck, center, alongX, 3, 0, alongX), "both elevated bridge directions can be placed");
            const auto overlay = [&](int x, int y) { return deck.cells.at({x, y}).overlay; };
            Check(MapGenBridgeTiles::HighDeckObjectClearance(offset.first, offset.second, overlay)
                  && !MapGenBridgeTiles::UnderHighDeck(offset.first, offset.second, overlay),
                  "the diagonal bridge object buffer is separate from the support lanes");
            const XY lane = alongX ? XY{20, 19} : XY{19, 20};
            auto broken = deck;
            broken.terrainObjects = std::make_shared<const std::set<XY>>(std::set<XY>{lane, offset});
            Check(CheckScene(broken).Count("high_bridge_object_clearance") == 2,
                  "the checker rejects trees on a side lane and at the diagonal offset");
            broken = deck;
            broken.foundations = {{{17, 18}, offset}};
            Check(CheckScene(broken).Count("high_bridge_object_clearance") == 1,
                  "the checker rejects a building whose foundation extends into the diagonal buffer");
            broken = deck;
            broken.wheelBlockedOverlays.resize(177);
            broken.wheelBlockedOverlays[176] = 1;
            broken.cells.at(offset).overlay = 176;
            Check(CheckScene(broken).Count("high_bridge_object_clearance") == 1,
                  "the checker rejects a rock overlay at the diagonal offset");
            auto obstructedDeck = openDeck;
            obstructedDeck.foundations = {{{17, 18}, offset}};
            Check(!StageElevatedDeck(obstructedDeck, center, alongX, 3, 0, alongX),
                  "placement rejects existing diagonal obstructions on wood and paved bridges");
        }
    }

    void SurfaceDecorationControls()
    {
        using MapGenLandformOutline::LocalVariation;
        // Measure the slider itself, apart from the shape's older amplitude
        // and frequency noise. In particular zero percent keeps each floor.
        for (double floor : {.30, .50}) {
            const MapGenControls::WaveRange calm(0,floor), neutral(50,floor), varied(100,floor);
            Check(calm.ShoulderDisplacement(.5)<.2 && neutral.ShoulderDisplacement(.5)==1.
                && varied.ShoulderDisplacement(.5)>2.4 && varied.ShoulderDisplacement(.1)==1.
                && varied.ShoulderDisplacement(.8)>3.,
                "the silhouette strongly separates the endpoints while retaining quiet reaches at high wave");
            const MapGenControls::WaveRange wave(25,floor);
            const LocalVariation reach(431u,103.,wave), repeat(431u,103.,wave);
            const double lo=floor+(1.-floor)*.40, hi=floor+(1.-floor)*.60;
            std::set<double> draws;
            for (int s=0;s<100;s+=20) {
                const auto at=reach.At(s);
                draws.insert(at.gain);
                Check(at.gain>=lo && at.gain<=hi && at.gain==repeat.At(s).gain && at.gain==reach.At(s+10.).gain,
                    "a twenty-cell reach deterministically varies the input within twenty percent before mapping");
            }
            Check(draws.size()==5 && reach.At(0).gain==reach.At(103).gain,
                "separate reaches draw separate gains and close on the first gain");
            Check(MapGenControls::WaveRange(0,floor).Sample(1.)==floor
                && MapGenControls::WaveRange(100,floor).Sample(1.)==1.,
                "local variation preserves both published gain limits");
            MapGenControls::WaveRange previous(1.);
            previous.spread = (1.-floor)*100./500.;
            const LocalVariation baseline(431u,103.,previous);
            const LocalVariation midpoint(431u,103.,MapGenControls::WaveRange(50,floor));
            for (double station : {-20.,0.,14.,28.,81.,103.,120.}) {
                const auto old=baseline.At(station), now=midpoint.At(station);
                Check(old.gain==now.gain && old.amplitude==now.amplitude && old.frequency==now.frequency
                    && old.course==now.course && old.phase==now.phase,
                    "the midpoint reproduces the previous full-gain shoreline including its short accents");
            }
        }
        std::array<int,3> active{}, accented{};
        for (int tier=0;tier<3;++tier) for (uint32_t seed=1;seed<=48;++seed) {
            const LocalVariation reach(seed,0.,MapGenControls::WaveRange(50*tier,.50));
            for (int station=0;station<200;station+=20) {
                const auto knot=reach.At(station);
                bool pulse=false;
                for (int offset : {2,5,8,11,14}) {
                    const auto sample=reach.At(station+offset);
                    active[tier] += sample.Activity()>.68;
                    pulse |= sample.frequency>knot.frequency+1e-6;
                }
                accented[tier] += pulse;
            }
        }
        Check(active[0]<active[1] && active[1]<active[2] && active[2]<2000
            && accented[0]<accented[1] && accented[1]<accented[2],
            "high wave increases the active share and short bursts while retaining calm lengths");
        {
            const LocalVariation guide(2958337573u,200.,MapGenControls::WaveRange(100,.50));
            const LocalVariation baseline(2958337573u,200.,MapGenControls::WaveRange(50,.50));
            int oldGuide=0,newGuide=0;
            for (int s=10;s<200;s+=20) {
                const double kind=guide.At(s).legacyWave;
                oldGuide+=kind==1.;
                newGuide+=kind==0.;
                Check(kind==guide.At(s+2.).legacyWave && baseline.At(s).legacyWave==0.,
                    "the same reach keeps its treatment and the reference has no full-wave overrides");
            }
            Check(oldGuide>0 && newGuide>0 && guide.At(0.).legacyWave==guide.At(200.).legacyWave,
                "one closed shoreline can mix both fitting guides and keeps the seam continuous");
        }
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map, 913);
        LoadTheaterFixture(*map, 0);
        const auto reset = [&] {
            ForCells(*map, [&](MapCell* cell, int x, int y) {
                cell->IsoTileTypeIndex = 0;
                cell->Height = cell->SlopeIndex = cell->Level = 0;
                cell->AltFlags = 0;
                cell->OverlayTypeIndex = -1;
                map->WorkAt(x, y).Byte(69) = 0;
            });
        };
        const auto paint = [&](int density, int wetness) {
            reset();
            map->config_.surfaceDensity = density;
            map->config_.wetness = wetness;
            map->PaintSurfacePatterns();
            std::vector<int> material;
            ForCells(*map, [&](const MapCell* cell, int, int) {
                const int tile = cell->IsoTileTypeIndex;
                const bool grass = tile == map->roughTileIndex_
                    || (tile >= map->clearToRoughLatIndex_ && tile < map->clearToRoughLatIndex_ + 16);
                const bool rocky = tile == map->sandTileIndex_
                    || (tile >= map->clearToSandLatIndex_ && tile < map->clearToSandLatIndex_ + 16);
                material.push_back(tile == 0 ? 0 : grass ? 1 : rocky ? 2 : 3);
            });
            return material;
        };
        const auto clear = [](const auto& material) { return std::count(material.begin(), material.end(), 0); };
        const auto off = paint(0, 50), low = paint(25, 50), normal = paint(50, 50), high = paint(85, 50);
        Check(static_cast<size_t>(clear(off)) == off.size() && clear(low) < clear(off)
              && clear(normal) < clear(low) && clear(high) < clear(normal),
              "surface density controls the share of undecorated tiles");
        Check(paint(50, 50) == normal, "the same seed reproduces material, patch area and outline");
        // Hold the actual paintable floor and seed fixed. Two finished maps can
        // expose different land even when the surface brush itself is identical.
        constexpr std::pair<int,double> waveLevels[]{{0,-1.}, {25,-.50}, {50,0.}, {75,.65}, {100,1.30}};
        for (const auto [percent,detail] : waveLevels) {
            map->config_.terrainWavePercent = percent;
            const auto& config = map->config_;
            const double displacement=(std::min)(1.,percent/50.);
            Check(std::abs(config.CliffWave()-(.30+.70*displacement))<1e-9
                && std::abs(config.WaterWave()-(.50+.50*displacement))<1e-9
                && config.CliffWaveProfile().detail==detail && config.WaterWaveProfile().detail==detail,
                "the terrain families reach full displacement at 50 and gain thirty percent detail in the upper half");
            Check(paint(50, 50) == normal, "surface paint stays identical at all terrain wave settings");
        }
        const auto dry = paint(50, 0), wet = paint(50, 100);
        Check(std::count(dry.begin(), dry.end(), 1) < std::count(wet.begin(), wet.end(), 1)
              && std::count(dry.begin(), dry.end(), 2) > std::count(wet.begin(), wet.end(), 2),
              "wetness promotes moist patches and reduces dry patches");

        const auto middle = static_cast<int16_t>(map->size_.mapWidth);
        const CellStruct start{middle, middle}, building{static_cast<int16_t>(middle + 16), middle};
        map->startingPoints_.emplace_back(0, start);
        map->neutralTechBuildings_.emplace_back();
        auto& tech = map->neutralTechBuildings_.back();
        strcpy_s(tech.name, "CAOILD");
        tech.width = tech.height = 2;
        const std::set<MapGenConnections::XY> groundRoutes{{start.X, start.Y}, {start.X + 1, start.Y + 1}};
        auto reserved = groundRoutes;
        reserved.emplace(start.X, start.Y + 1);
        const auto paved = [&](int x, int y) {
            const int tile = map->GetCellAt(x, y)->IsoTileTypeIndex;
            return tile == map->paveTileIndex_
                || (tile >= map->clearToPaveLatIndex_ && tile < map->clearToPaveLatIndex_ + 16);
        };
        const auto collectPavement = [&] {
            std::array<std::set<MapGenConnections::XY>, 2> sites;
            ForCells(*map, [&](const MapCell*, int x, int y) {
                if (paved(x, y)) sites[x >= start.X + 8].emplace(x, y);
            });
            return sites;
        };
        const auto paintPavement = [&](int density, int wetness) {
            map->structures_.clear();
            reset();
            map->RecordPlacedBuilding(building, tech.name, tech.width, tech.height);
            map->config_.surfaceDensity = density;
            map->config_.wetness = wetness;
            map->PaintSurfacePatterns(reserved, groundRoutes);
            return collectPavement();
        };
        const auto full = paintPavement(100, 50);
        Check(paved(start.X, start.Y) && paved(start.X + 1, start.Y + 1)
              && paved(building.X, building.Y) && paved(building.X + 1, building.Y + 1)
              && !paved(start.X, start.Y + 1),
              "all sites draw pavement at 100, including compatible routes and tech foundations");
        const auto disabled = paintPavement(0, 50);
        Check(disabled[0].empty() && disabled[1].empty()
              && MapGenControls::PavementChance(0) == 0 && MapGenControls::PavementChance(100) == 1
              && MapGenControls::PavementChance(25) > .5
              && MapGenControls::PavementChance(50) > MapGenControls::PavementChance(25),
              "pavement site probability rises quickly from zero and reaches certainty");
        bool wholeSites = true, switched = false;
        auto previous = disabled;
        for (int density : {5, 25, 50, 75, 95}) {
            const auto current = paintPavement(density, 100);
            for (size_t i = 0; i < current.size(); ++i) {
                wholeSites &= (current[i].empty() || current[i] == full[i])
                    && (previous[i].empty() || current[i] == previous[i]);
                switched |= current[i] != previous[i];
            }
            previous = current;
        }
        Check(wholeSites && switched, "density enables intact site patches without changing their shape");

        const auto previousSeed = map->config_.mapRngSeed;
        bool reachesOut = false;
        std::set<size_t> patchSizes;
        for (uint32_t seed = 0; seed < 8; ++seed) {
            reset();
            map->config_.mapRngSeed = seed;
            map->config_.surfaceDensity = 100;
            map->PaintConcreteDecoration(reserved, groundRoutes);
            const auto sites = collectPavement();
            patchSizes.insert(sites[0].size());
            for (const auto& at : sites[0])
                reachesOut |= at.first < start.X - 2 || at.first > start.X + 3
                    || at.second < start.Y - 2 || at.second > start.Y + 3;
        }
        map->config_.mapRngSeed = previousSeed;
        Check(reachesOut && patchSizes.size() > 2, "site patches vary and can extend outside the start clearance area");

        MapCell surface{};
        surface.IsoTileTypeIndex = 0;
        const int clearRock = map->SurfaceRockWeight(&surface);
        surface.IsoTileTypeIndex = map->sandTileIndex_;
        Check(clearRock == 10 && map->SurfaceRockWeight(&surface) == 2 * clearRock,
              "Temperate gravel uses twice the normal rock probability");
        map->config_.theater = 1;
        Check(map->SurfaceRockWeight(&surface) == clearRock, "Snow gravel has the normal rock probability");
        surface.IsoTileTypeIndex = map->shorePieces_ + 21;
        bool testedRough = false, testedWater = false;
        for (size_t i = 0; i < map->tileCellAttrs_[surface.IsoTileTypeIndex].size(); ++i) {
            const auto* frame = map->TileCellAttrAt(surface.IsoTileTypeIndex, static_cast<int>(i));
            if (!frame || !frame->hasFrame) continue;
            surface.Height = static_cast<uint8_t>(i);
            if (frame->terrainType == 14)
                testedRough |= map->SurfaceRockWeight(&surface) * 10 == 13 * clearRock;
            else if (frame->terrainType == 9 || frame->terrainType == 10)
                testedWater |= map->SurfaceRockWeight(&surface) == 0;
        }
        Check(testedRough && testedWater, "the rough frames within native SH22 accept rocks at 1.3x and its wet frames reject rocks");
    }

    void StartingMineralStyles()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map, 0);
        auto settings = map->GetSettings();
        settings.MinTiberium = settings.MaxTiberium = 1100;
        map->SetSettings(settings);
        auto cfg = Config(145, 0, 0);
        cfg.landType = RmLandType::Inland;
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        cfg.playerCount = 4;
        cfg.startingArea = 600;
        Check(map->GenerateMapBody(cfg), "the starting mineral styles fixture initializes");
        LoadRampAttrs(*map);
        map->CreateStartingPoints();
        auto before = map->RNG();
        map->AddTiberium();
        auto after = map->RNG();
        Check(before.Next() == after.Next(), "choosing each starting field style preserves the main RNG stream");

        const auto budgets = map->MeasureResourceBudgets();
        Check(budgets.size() == 4, "all four starts receive mineral plans");
        if (budgets.size() != 4) return;
        const auto& reference = budgets.front()[0];
        std::set<int> oreCellCounts;
        for (const auto& budget : budgets) {
            const auto& base = budget[0];
            oreCellCounts.insert(base[0]);
            Check(base[1] == reference[1] && base[3] == reference[3]
                && base[1] > 0 && base[3] > 0 && base[4] > 0,
                "each style supplies equal ore and gem prices and has an ore pillar");
        }
        Check(oreCellCounts.size() > 1, "one map can have compact and sparse starting ore fields");
        std::map<uint8_t,std::vector<std::pair<int,int>>> gems;
        ForCells(*map,[&](MapCell* cell,int x,int y) {
            if (cell->OverlayTypeIndex<27 || cell->OverlayTypeIndex>38 || !map->IsStartClearArea(x,y)) return;
            const auto owners=map->resourceOwners_[x+y*map->size_.workSide];
            gems[owners].emplace_back(x,y);
        });
        std::set<std::vector<std::pair<int,int>>> outlines;
        for (const auto& [owners,plot] : gems) {
            if (plot.size()<4) continue;
            std::vector<std::pair<int,int>> silhouette;
            for (unsigned symmetry=0;symmetry<8;++symmetry) {
                auto oriented=plot;
                int left=INT_MAX,top=INT_MAX;
                for (auto& [x,y] : oriented) {
                    if (symmetry&1) std::swap(x,y);
                    if (symmetry&2) x=-x;
                    if (symmetry&4) y=-y;
                    left=(std::min)(left,x);
                    top=(std::min)(top,y);
                }
                for (auto& [x,y] : oriented) {x-=left;y-=top;}
                std::sort(oriented.begin(),oriented.end());
                if (silhouette.empty() || oriented<silhouette) silhouette=std::move(oriented);
            }
            Check(outlines.insert(std::move(silhouette)).second,
                "starting gems grow independent shapes even after allowing rotation and reflection");
        }
        Check(outlines.size()==4,"the four starting gem plots are large enough to differ geometrically");
        const auto scene=map->CaptureTerrainConnections();
        std::vector<MapGenConnections::Issue> issues;
        map->AuditResources(scene, issues);
        Check(issues.empty(), "mixed starting fields pass the mineral placement and fairness audit");
        auto& wild=map->wildResourceBudget_;
        const auto original=wild;
        ++wild[0];
        ++wild[2];
        ++wild[4];
        issues.clear();
        map->AuditResources(scene,issues);
        Check(issues.empty(),"field and pillar counts do not enter the resource price comparison");
        ++wild[3];
        map->AuditResources(scene,issues);
        Check(std::any_of(issues.begin(),issues.end(),[](const auto& issue) {return issue.code=="nearby_resources";}),
            "the audit still catches a wild gem price mismatch");
        wild=original;
    }

    void OreFieldUsesSettledGround()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map, 913);
        LoadTheaterFixture(*map, 0);
        Check(map->overlayTypes_.size() > 173 && map->overlayTypes_[26].wall
              && map->overlayTypes_[173].isARock && map->ToTiberiumIdx(27) >= 0
              && map->ToTiberiumIdx(102) >= 0 && map->ToTiberiumIdx(113) >= 0,
              "native overlay positions identify walls, rocks, and every ordinary mine frame");
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            cell->IsoTileTypeIndex = 0;
            cell->Height = cell->SlopeIndex = cell->Level = 0;
            cell->AltFlags = 0;
            cell->OverlayTypeIndex = -1;
            cell->OverlayData = 0;
            map->WorkAt(x, y).Byte(69) = 0;
        });
        const auto middle = static_cast<int16_t>(map->size_.mapWidth);
        const CellStruct rampSeed{middle, middle};
        const CellStruct overlaySeed{static_cast<int16_t>(middle + 16), middle};
        auto* ramp = map->GetCellAt(rampSeed.X, rampSeed.Y);
        ramp->IsoTileTypeIndex = map->rampBaseIndex_ + 4;
        ramp->SlopeIndex = 5;
        auto* covered = map->GetCellAt(overlaySeed.X, overlaySeed.Y);
        covered->OverlayTypeIndex = 0;
        covered->OverlayData = 4;

        std::set<MapGenConnections::XY> reserved;
        ForCells(*map,[&](MapCell*,int x,int y) {
            if (y%3 == 0) reserved.emplace(x,y);
        });
        auto settings = map->GetSettings();
        settings.MinTiberium = settings.MaxTiberium = 1375;
        map->SetSettings(settings);
        map->AddTiberium(&reserved);
        Check(std::any_of(reserved.begin(),reserved.end(),[&](const auto at) {
                  return MapGenOre::OverlayKind(map->GetCellAt(at.first,at.second)->OverlayTypeIndex)
                      != MapGenOre::Kind::None;
              }),"driveable minerals can cross the travel marking");
        Check(std::none_of(map->terrainObjects_.begin(),map->terrainObjects_.end(),[&](const auto& object) {
                  return reserved.count({object.coords.X,object.coords.Y}) != 0;
              }),"blocking mineral objects stay off all protected travel cells");
        Check(ramp->OverlayTypeIndex < 0, "a settled ramp stays clear of minerals");
        Check(covered->OverlayTypeIndex == 0 && covered->OverlayData == 4,
              "resource placement preserves an existing non-ore overlay");
        int ore = 0, gems = 0;
        std::set<int> oreLevels;
        ForCells(*map, [&](MapCell* cell, int, int) {
            if (map->ToTiberiumIdx(cell->OverlayTypeIndex) < 0) return;
            Check(cell->SlopeIndex == 0, "resource fields occupy flat ground");
            if (cell->OverlayTypeIndex >= 102) {
                ++ore;
                oreLevels.insert(cell->OverlayData);
            } else ++gems;
        });
        Check(ore > 1 && gems > 1 && oreLevels.size() >= 3 && oreLevels.count(11),
              "the interior and edges of finished deposits follow the native smoothing rule");
        map->RecalculateCellAttributes();
        const auto before = map->CaptureTerrainConnections();
        map->PaintMineralGround();
        map->RecalculateCellAttributes();
        const auto after = map->CaptureTerrainConnections();
        const auto inFamily = [](int tile, int plain, int transition) {
            return tile == plain || (tile > transition && tile <= transition + 15);
        };
        int groundBesideMinerals = 0;
        for (const auto& [at, original] : before.cells) {
            const auto& painted = after.cells.at(at);
            Check(painted.overlay == original.overlay && painted.overlayData == original.overlayData
                && painted.level == original.level && painted.ramp == original.ramp,
                "mineral ground painting preserves the mineral overlay and ground heights");
            const bool sand = inFamily(painted.tile, map->greenTileIndex_, map->clearToGreenLatIndex_);
            const bool rocky = inFamily(painted.tile, map->sandTileIndex_, map->clearToSandLatIndex_);
            const bool grass = inFamily(painted.tile, map->roughTileIndex_, map->clearToRoughLatIndex_);
            if (map->ToTiberiumIdx(original.overlay) < 0) {
                if (painted.tile == original.tile) continue;
                Check(original.overlay < 0 && original.ramp == 0, "patches spread only onto open flat ground");
                if (!before.terrainObjects || !before.terrainObjects->count(at))
                    groundBesideMinerals += sand || rocky || grass;
                continue;
            }
            if (original.overlay >= 102) {
                Check(sand || rocky || painted.tile == original.tile, "ore ground uses the sandy or rocky families");
            } else {
                Check(grass || painted.tile == original.tile, "gem ground uses the darker grass family");
            }
        }
        Check(groundBesideMinerals > 0, "mineral ground patches extend beyond the deposits and pillars");
        std::vector<MapGenConnections::Issue> issues;
        map->AuditResources(after, issues);
        Check(issues.empty(), "smoothed unowned fields and their pillars pass the final audit");
    }

    void OrePillarInteriors()
    {
        int previous=-1;
        for(int density:{0,10,25,50,75,100}) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,913);LoadTheaterFixture(*map,0);
            auto settings=map->GetSettings();settings.MinTiberium=settings.MaxTiberium=density*55/2;map->SetSettings(settings);
            ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Level=4;c->Height=0;c->SlopeIndex=0;c->OverlayTypeIndex=-1;});
            map->AddTiberium();std::vector<CellStruct> pillars;
            for(const auto&o:map->terrainObjects_)if(o.typeName && std::string(o.typeName).find("TIBTRE")==0) {
                for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx) {
                    const auto*c=map->GetCellAt(o.coords.X+dx,o.coords.Y+dy);
                    Check(c && ((dx || dy) ? map->ToTiberiumIdx(c->OverlayTypeIndex)>=0 : c->OverlayTypeIndex<0),
                          "each pillar clears its center and has eight ore neighbors");
                }
                for(const auto p:pillars)Check((std::max)(std::abs(p.X-o.coords.X),std::abs(p.Y-o.coords.Y))>=2,"one or more cells separate ore pillars");
                pillars.push_back(o.coords);
            }
            Check(static_cast<int>(pillars.size())>=previous,"higher ore budgets increase the pillar quota on identical ore input");
            if(!density)Check(pillars.empty(),"zero ore budget creates no pillars");
            bool testedPillarHole = false;
            constexpr int smoothed[] = {0,0,1,3,4,6,7,8,10,11};
            for (const auto pillar : pillars) for (int dy : {-1,1}) {
                const int x = pillar.X, y = pillar.Y+dy;
                const auto* ore = map->GetCellAt(x,y);
                int deposits = 0;
                int concealed = 0;
                for (int sy = -1; sy <= 1; ++sy) for (int sx = -1; sx <= 1; ++sx) {
                    const auto* cell = map->GetCellAt(x+sx,y+sy);
                    deposits += cell && map->ToTiberiumIdx(cell->OverlayTypeIndex) >= 0;
                    concealed += std::any_of(pillars.begin(),pillars.end(),[&](CellStruct p) {
                        return p.X == x+sx && p.Y == y+sy;
                    });
                }
                Check(ore && ore->OverlayData == smoothed[deposits],
                    "ore next to a pillar follows the editor's smoothing of actual overlays");
                testedPillarHole |= concealed && smoothed[deposits+concealed] > smoothed[deposits];
            }
            if (density >= 25) Check(testedPillarHole,"the density case exercises a visible gap under a pillar");
            previous=static_cast<int>(pillars.size());std::printf("ORE-INTERIOR density=%d pillars=%zu\n",density,pillars.size());
        }
    }

    void DirtRoadBorder()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,317);LoadTheaterFixture(*map,0);
        auto scene=map->CaptureTerrainConnections();scene.cells.clear();
        const int tile=map->dirtRoadStraightIndex_+55;
        for(int y=0;y<3;++y)for(int x=0;x<2;++x)scene.cells[{x,y}]={tile,x,4,0,false,false};
        Check(MapGenConnections::Check(scene).HardErrors()==0,"roads may have uncapped exits facing outside the actual map boundary");
        scene.cells[{0,3}]={0,0,4,0,false,false};
        Check(MapGenConnections::Check(scene).Count("road_port")==1,"an open road inside the map still requires a matching road or end cap");
    }

    void CliffBackfaceReturns()
    {
        const auto out=std::filesystem::path("MapGenerator/Release/TrailRhythmBridgeCliffQA/Cliffs");std::filesystem::create_directories(out);
        int totalBefore=0,totalAfter=0;
        for(uint32_t seed:{3u,42u,7319u}) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,seed);LoadTheaterFixture(*map,0);
            map->baseLevel_=0;map->config_.connectivity=96;map->terrainObjects_.clear();map->structures_.clear();
            ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Level=0;c->Height=c->SlopeIndex=0;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=0;});
            // Freeze the user's simpler circle, translating only its centre.
            std::ifstream reference("MapGenerator/Tests/Fixtures/TrailRhythmBridgeCliff/reference.state");std::string line;std::getline(reference,line);
            while(std::getline(reference,line)) {
                std::istringstream row(line);int x,y,t,sub,z;row>>x>>y>>t>>sub>>z;
                if(x>=90 && x<=120 && y>=80 && y<=113)if(auto*c=map->GetCellAt(x-24,y-16))c->Level=z;
            }
            const auto returns=[&]() {int count=0;
                ForCells(*map,[&](MapCell*c,int x,int y){
                    if(c->Level!=4 || x+y>=155)return;
                    const auto* east=map->GetCellAt(x+1,y);const auto* south=map->GetCellAt(x,y+1);
                    count+=east && east->Level==0;count+=south && south->Level==0;
                });return count;
            };
            const auto name=std::to_string(seed);WriteConnectionState(*map,out/(name+"-input.state"));
            auto baseline=std::make_unique<RandomMapGenerator>();Prepare(*baseline,seed);LoadTheaterFixture(*baseline,0);baseline->baseLevel_=0;
            ForCells(*baseline,[&](MapCell*c,int x,int y){*c=*map->GetCellAt(x,y);baseline->WorkAt(x,y).Byte(69)=0;});
            baseline->PlaceCliffs();baseline->CorrectCliffTiles();baseline->RepairCliffPieces();baseline->FillGreenPlaceholders();baseline->RefineConnectedTiles(false);
            WriteConnectionState(*baseline,out/(name+"-before.state"));
            Check(baseline->AuditTerrainConnections().HardErrors()==0,"the original reference circle also assembles into legal native cliff images");
            const int before=returns();const auto random=map->RNG();map->VaryCliffRuns();const int after=returns();
            auto actual=map->RNG(),expected=random;Check(actual.Next()==expected.Next(),"back-facing cliff returns preserve the main random stream");
            WriteConnectionState(*map,out/(name+"-varied.state"));
            map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->FillGreenPlaceholders();map->RefineConnectedTiles(false);
            const auto audit=map->AuditTerrainConnections();WriteConnectionState(*map,out/(name+".state"));std::ofstream(out/(name+".json"))<<audit.Json();
            std::ofstream dump(out/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            totalBefore+=before;totalAfter+=after;
            Check(audit.HardErrors()==0 && IncompleteStructuralImages(*map)==0,"the reshaped reference circle uses complete native cliff images and legal joins");
            std::printf("CLIFF-BACKFACES seed=%u returns=%d/%d hard=%d\n",seed,before,after,audit.HardErrors());
        }
        Check(totalAfter>=totalBefore+6,"short returns introduce other face directions into the original circle's upper half");
    }

    void DirectBridgeRoadReference()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(517);cfg.overrideMapWidth=cfg.overrideMapHeight=80;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"updated direct bridge reference initializes");LoadRampAttrs(*map);
        ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=0;c->OverlayTypeIndex=-1;c->AltFlags=0;});
        std::ifstream input("MapGenerator/Tests/Fixtures/TrailRhythmBridgeCliff/bridge-connections.state");std::string line;std::getline(input,line);
        while(std::getline(input,line)) {
            std::istringstream row(line);int x,y,t,sub,z,ramp,lock,mark,o,data;row>>x>>y>>t>>sub>>z>>ramp>>lock>>mark>>o>>data;
            auto*c=map->GetCellAt(x,y);if(!c)continue;c->IsoTileTypeIndex=t;c->Height=static_cast<uint8_t>(sub);c->Level=z;c->OverlayTypeIndex=o;c->OverlayData=static_cast<uint8_t>(data);
            const auto*f=map->TileCellAttrAt(t,sub);c->SlopeIndex=f?f->rampType:0;
        }
        const auto scene=map->CaptureTerrainConnections();const auto banks=MapGenConnections::RoadBridgeLandings(scene);
        int accepted=0,low=0,high=0,left=0,right=0;
        for(const auto& bank:banks)for(int lane=0;lane<2;++lane) {
            const auto p=bank.RoadPort(lane);const auto*c=map->GetCellAt(p.x,p.y);if(!map->IsDirtRoadTile(c))continue;
            const auto& shape=scene.roadShapes.at(c->IsoTileTypeIndex);int ax=p.x,ay=p.y,az=c->Level;
            for(const auto& f:shape.frames)if(f.sub==c->Height){ax-=f.x;ay-=f.y;az-=f.z;break;}
            bool matched=false;for(const auto& end:shape.ports)matched|=ax+end.x==p.x && ay+end.y==p.y && az+end.datum==p.z && end.dir==p.dir;
            if(!matched)continue;
            auto test=scene;test.roadShapes.clear();test.roadShapes.emplace(c->IsoTileTypeIndex,scene.roadShapes.at(c->IsoTileTypeIndex));
            // Restrict the road catalogue to this one taught strip, then
            // erase unrelated copies. Its outside end is an actual boundary.
            std::set<MapGenConnections::XY> footprint;for(const auto& f:shape.frames)footprint.emplace(ax+f.x,ay+f.y);
            for(auto& e:test.cells)if(e.second.tile==c->IsoTileTypeIndex && !footprint.count(e.first)){e.second.tile=0;e.second.sub=0;}
            const int ox=p.x+MapGenRoads::DX[bank.dir],oy=p.y+MapGenRoads::DY[bank.dir];test.cells.erase({ox,oy});
            const auto valid=MapGenConnections::Check(test);
            const auto issueAt=[&](const MapGenConnections::Audit& audit){int count=0;for(const auto& issue:audit.issues)count+=issue.code=="road_port" && issue.x==p.x && issue.y==p.y;return count;};
            Check(issueAt(valid)==0,"every taught low/high left/right road port joins directly to the three-cell bridge end");
            auto wrong=test;for(const auto& xy:footprint)++wrong.cells.at(xy).level;
            Check(issueAt(MapGenConnections::Check(wrong))>0,"a direct bridge road at the wrong walk height is rejected");
            auto blocked=test;const MapGenConnections::XY third{bank.x+(MapGenRoads::DY[bank.dir]?(lane?-1:1):0),bank.y+(MapGenRoads::DX[bank.dir]?(lane?-1:1):0)};
            blocked.cells.at(third).tile=map->shorePieces_;blocked.cells.at(third).sub=0;
            Check(issueAt(MapGenConnections::Check(blocked))>0,"one shore cell in the unused third lane disables the entire direct bridge connection");
            ++accepted;if(bank.z==0)++low;else ++high;if(lane)++right;else ++left;
        }
        Check(accepted==16 && low==8 && high==8 && left==8 && right==8,"all sixteen updated teaching connections cover both bridge kinds and lateral alignments");
        auto illegal=scene;const auto road=scene.cells.at({37,58});bool injected=false;
        for(const auto& e:scene.cells)if(!injected && !scene.shapes.count(e.second.tile) && e.second.level==0) {
            bool apron=false;for(const auto& bank:banks)apron|=bank.Contains(e.first.first,e.first.second,e.second.level);if(apron)continue;
            for(int yy=-1;yy<=1 && !injected;++yy)for(int xx=-1;xx<=1;++xx) {
                const auto n=scene.cells.find({e.first.first+xx,e.first.second+yy});if(n==scene.cells.end())continue;
                const auto s=scene.shapes.find(n->second.tile);if(s==scene.shapes.end() || s->second.kind!=MapGenConnections::Kind::Shore)continue;
                illegal.cells[e.first]=road;injected=true;break;
            }
        }
        Check(MapGenConnections::Check(illegal).Count("road_shore_reservation")>0,"a road outside the exact three-cell low bridge apron is rejected by the whole-map audit");
        std::printf("DIRECT-BRIDGE-REFERENCE accepted=%d low=%d high=%d left=%d right=%d\n",accepted,low,high,left,right);
    }

    void BridgeShoreFallbackReplay()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(167676062u);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen bridge/shore fallback field initializes");LoadRampAttrs(*map);
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/TrailRhythmBridgeCliff/167676062-regions.state",true,true)==0,"the unchanged bridge/shore input has legal native terrain");
        const auto before=map->CaptureTerrainConnections();int blocked=0,capped=0;
        for(const auto& bank:map->RoadBridgeLandings())if(!bank.direct) {
            ++blocked;
            const CellStruct landing{static_cast<int16_t>(bank.x),static_cast<int16_t>(bank.y)};
            capped+=map->BuildBridgeApproachRoad(landing,MapGenRoads::DX[bank.dir],MapGenRoads::DY[bank.dir]);
        }
        Check(blocked>0 && capped>0,"the shared low/high bridge approach builder falls back to natural end caps when any apron lane belongs to a shore");
        const auto after=map->CaptureTerrainConnections();
        for(const auto& e:before.cells) {
            const auto s=before.shapes.find(e.second.tile);if(s==before.shapes.end() || s->second.kind!=MapGenConnections::Kind::Shore)continue;
            const auto& c=after.cells.at(e.first);
            Check(std::tie(c.tile,c.sub,c.level,c.ramp)==std::tie(e.second.tile,e.second.sub,e.second.level,e.second.ramp),"the fallback retains every original native shore frame unchanged");
        }
        Check(map->AuditTerrainConnections().HardErrors()==0,"natural bridge caps preserve the full shoreline and all road ports");
        std::printf("BRIDGE-SHORE-FALLBACK blocked=%d capped=%d\n",blocked,capped);
    }

    void BridgeLandingReliefReplay()
    {
        for(uint32_t seed:{31001u,31002u}) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(seed);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.slopeDensity=100;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen bridge landing relief input initializes");LoadRampAttrs(*map);
            const auto base=std::filesystem::path("MapGenerator/Tests/Fixtures/TrailRhythmBridgeCliff")/("hill-"+std::to_string(seed));
            Check(ReplayConnectionState(*map,base.string()+"-rejected.state",true,true)>0 && map->AuditTerrainConnections().Count("road_port")>0,"the exact original hill solve is rejected when it lifts a direct bridge landing");
            Check(ReplayConnectionState(*map,base.string()+"-before.state",true,true)==0,"the unchanged pre-hill bridge and road field is legal");
            const auto banks=map->RoadBridgeLandings();
            const int originalDatum=map->baseLevel_;
            map->GenerateOrganicHills();
            const int datumShift=map->baseLevel_-originalDatum;
            for(const auto& bank:banks)if(bank.direct)for(int lane=-1;lane<=1;++lane) {
                const auto*c=map->GetCellAt(bank.x+(MapGenRoads::DY[bank.dir]?lane:0),bank.y+(MapGenRoads::DX[bank.dir]?lane:0));
                Check(c && c->Level==bank.z+datumShift && !c->SlopeIndex,
                      "all three original bridge landing cells retain their flat walk plane after a common datum shift");
            }
            Check(map->AuditTerrainConnections().HardErrors()==0,"the exact original pre-hill field now finishes with legal direct bridge ports");
        }
    }

    void NestedCliffExitCounterexample()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,123);LoadTheaterFixture(*map,0);
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/TrailRhythmBridgeCliff/123-inaccessible.state",true,true)==0,"the original nested-terrace counterexample has complete legal cliff and ramp art");
        Check(UnreachablePlateauCells(*map)==275,"the frozen original layout still exposes the upper terrace's lost exit instead of passing on art checks alone");
    }

    void HighWoodBridgeTravelBenefit()
    {
        Check(!MapGenWoodBridges::SavesTravel(44,15) && MapGenWoodBridges::SavesTravel(45,15)
            && MapGenWoodBridges::SavesTravel(46,15),"elevated bridges accept savings of exactly thirty cells and reject twenty-nine");
        Check(MapGenWoodBridges::SavesTravel(-1,15) && !MapGenWoodBridges::SavesTravel(-2,15),"elevated bridges can connect disconnected banks but never invalid endpoints");
        for(int halfLength:{8,28}) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,317);LoadTheaterFixture(*map,0);
            map->baseLevel_=4;map->config_.connectivity=100;map->terrainObjects_.clear();map->structures_.clear();map->startingPoints_.clear();
            ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=std::abs(x-80)<=6 && std::abs(y-80)<=halfLength?0:4;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=0;});
            map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->FillGreenPlaceholders();map->RepairTerrainConnections();
            Check(map->AuditTerrainConnections().HardErrors()==0,"a finite dry gorge assembles before the elevated bridge travel comparison");
            map->PlaceHighWoodBridges();
            if(halfLength==8)Check(map->placedBridges_.empty(),"a short detour around the dry gorge does not justify an elevated bridge");
            else Check(!map->placedBridges_.empty(),"the same gorge cross-section receives a bridge when the existing detour saves at least thirty cells");
            Check(map->AuditTerrainConnections().HardErrors()==0,"travel-selected high bridges retain all complete native terrain constraints");
            std::printf("HIGH-BRIDGE-BENEFIT gorge-half-length=%d bridges=%zu\n",halfLength,map->placedBridges_.size());
        }
    }

    void ShoreApronAndBridgeVisibility()
    {
        using namespace MapGenConnections;
        Snapshot scene;
        auto& shore = scene.shapes[100];
        shore.kind = Kind::Shore;
        shore.tile = 100;
        shore.width = shore.height = 1;
        shore.frames.push_back({0, 0, 0, 0, 0, 14});
        auto& ramp = scene.shapes[200];
        ramp.kind = Kind::Ramp;
        ramp.tile = 200;
        ramp.width = ramp.height = 1;
        ramp.frames.push_back({0, 0, 0, 0, 4, 0});
        scene.cells[{12, 10}] = {100, 0, 4};
        scene.cells[{11, 10}] = {40, 0, 3, 12};
        scene.cells[{12, 9}] = {200, 0, 4, 4};
        const auto missing = CheckScene(scene);
        Check(missing.Count("beach_blocked") == 1, "the high edge of a lower ordinary slope still needs a shore apron");
        Check(missing.Count("ramp_shore_clearance") == 1, "a native cliff ramp needs an apron on its lower plane");
        scene.cells[{11, 10}] = {0, 0, 4, 0, false, true};
        scene.cells[{12, 9}] = {0, 0, 4, 0, false, true};
        const auto fixed = CheckScene(scene);
        Check(fixed.Count("beach_blocked") == 0 && fixed.Count("ramp_shore_clearance") == 0,
              "a one-cell flat green apron separates both kinds of slopes from the shore");

        // The shore can reach a low clear filler on the diagonal even
        // though a native island's rock face covers that filler.
        const XY filler{13, 11};
        scene.cells[filler] = {0, 0, 4};
        auto& rock = scene.shapes[300];
        rock = {300, 0, -1, 1, 1, Kind::Cliff, {{0, 0, 0, 4, 0, 15}}, {}};
        scene.cells[{14, 12}] = {300, 0, 8};
        Check(ShoreBeachCells(scene).count(filler) == 1, "mainland aprons may create a passable strip behind cliff art");
        auto mainland = scene;
        mainland.shapes[400] = {400, 0, -1, 1, 1, Kind::Water, {{0, 0, 0, 0, 0, 9}}, {}};
        mainland.cells[{13, 12}] = {400, 0, 4};
        Audit coveredSeam;
        AuditShoreCoverage(mainland,coveredSeam);
        Check(!ShoreBeachCells(mainland).count(filler) && !coveredSeam.Count("unbanked_land_edge"),
              "a covered mainland bank touching open water keeps its clear filler during beach painting");
        auto reef = mainland.shapes.at(400);
        reef.tile = 401;
        reef.slot = 14;
        mainland.shapes[401] = reef;
        mainland.cells.at({13, 12}).tile = 401;
        Check(!TouchesOrdinaryWater(mainland, filler, 4) && !ShoreBeachCells(mainland).count(filler)
                  && CheckScene(mainland).Count("beach_missing") == 0,
              "late reef art keeps the same covered filler without opening a navigable water cell");
        // Put a native wet face on the outside of a closed coast. All four
        // direct neighbors of the filler are still dry or cliff. The
        // independent map audit can recover this ownership from the tiles.
        scene.shapes[400] = mainland.shapes.at(400);
        scene.shapes[500] = {500, 0, -1, 1, 1, Kind::WaterCliff, {{0, 0, 0, 0, 0, 15}}, {}};
        scene.cells[{14, 11}] = {500, 0, 4};
        for (const XY at : {XY{12,11},XY{13,10},XY{13,12}}) scene.cells[at] = {0, 0, 4, 0, false, true};
        for (int x = 10; x <= 16; ++x) for (int y = 8; y <= 14; ++y)
            scene.cells.emplace(XY{x,y},Cell{400,0,4});
        Check(ShoreBeachCells(scene).count(filler) == 0 && CheckScene(scene).Count("beach_missing") == 0,
              "the closed wet cliff's covered filler is recognized without a generation mark");
        Check(ShoreBeachCells(scene,nullptr,nullptr,ShoreApronUse::PreserveGrade).count(filler) == 1,
              "the covered filler stays flat even when the apron does not paint it");
        scene.cells[{14,12}] = {400,0,4};
        Check(ShoreBeachCells(scene).count(filler) == 1 && CheckScene(scene).Count("beach_missing") == 1,
              "an exposed flat cell at the same place still requires GreenTile");

        Snapshot bridges;
        bridges.cells[{20, 20}] = {0, 0, 4, 0, false, false, false, 83};
        bridges.cells[{22, 22}].level = 8;
        bridges.cells[{26, 20}] = {0, 0, 0, 0, false, false, false, MapGenWoodBridges::OverlayX};
        bridges.cells[{26, 19}].level = 0;
        bridges.cells[{26, 21}].level = 0;
        bridges.cells[{27, 22}].level = 6;
        bridges.cells[{30, 30}].level = 4;
        bridges.cells[{31, 31}].level = 6;
        bridges.bridgeRepairHuts.emplace_back(30, 30);
        const auto covered = CheckScene(bridges);
        Check(covered.Count("bridge_deck_occluded") == 2 && covered.Count("bridge_hut_occluded") == 1,
              "the height threshold covers a low deck, the side lane of an elevated deck, and a repair hut");
        --bridges.cells.at({22, 22}).level;
        --bridges.cells.at({27, 22}).level;
        --bridges.cells.at({31, 31}).level;
        const auto visible = CheckScene(bridges);
        Check(visible.Count("bridge_deck_occluded") == 0 && visible.Count("bridge_hut_occluded") == 0,
              "the view stays clear one level below the threshold, using the bridge's elevated plane");
        const auto heights = [](XY at) { return at == XY{7, 7} || at == XY{8, 8} ? 20 : -1; };
        XY obstruction;
        Check(TerrainViewBlocked({0, 0}, 6, heights, &obstruction) && obstruction == XY{7, 7},
              "the maximum view distance includes seven cells");
        const auto distant = [](XY at) { return at == XY{8, 8} ? 20 : -1; };
        Check(!TerrainViewBlocked({0, 0}, 4, distant), "the eighth diagonal cell is outside the visibility rule");

        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(317,0,0);
        cfg.overrideMapWidth = 80;
        cfg.overrideMapHeight = 120;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg), "the bridge apron uses native terrain and overlay metadata");
        const XY deck{80,80};
        auto* surface = map->GetCellAt(deck.first,deck.second);
        for (const bool paved : {false,true}) {
            const auto overlay = MapGenBridgeTiles::LowOverlay(true,80,0,13,paved);
            if (paved) map->frozenHighwayPaving_ = {deck};
            surface->IsoTileTypeIndex = map->clearTileIndex_;
            surface->OverlayTypeIndex = overlay;
            surface->OverlayData = 2;
            map->EnsureShoreBeach({{deck,map->shorePieces_}});
            Check(map->IsGreenGroundTile(surface) && surface->OverlayTypeIndex == overlay && surface->OverlayData == 2,
                "dry ground under a wooden or paved low deck receives GreenTile and retains its native deck lane");
        }
        auto fixedGround = std::make_shared<TerrainReservations>();
        fixedGround->frames.insert(deck);
        map->frozenTerrainReservations_ = fixedGround;
        surface->IsoTileTypeIndex = map->clearTileIndex_;
        map->EnsureShoreBeach({{deck,map->shorePieces_}});
        Check(surface->IsoTileTypeIndex == map->clearTileIndex_,
            "painting beneath an overlay deck still respects separately fixed native ground");
        map->frozenTerrainReservations_.reset();
        map->frozenHighwayPaving_.clear();

        // The elevated overlay protects the grade of all three lanes. The
        // same ground must still accept a beach or flat water texture.
        surface->OverlayTypeIndex = MapGenBridgeTiles::PavedHighX;
        map->frozenHighwayPaving_ = {deck};
        std::map<XY,int> deckBeach;
        for (int lane = -1; lane <= 1; ++lane) {
            const XY at{deck.first,deck.second+lane};
            auto* floor = map->GetCellAt(at.first,at.second);
            floor->IsoTileTypeIndex = map->clearTileIndex_;
            floor->Height = floor->SlopeIndex = 0;
            floor->Level = 4;
            deckBeach.emplace(at,map->shorePieces_);
        }
        map->RegisterFixedTerrain();
        map->EnsureShoreBeach(deckBeach);
        for (const auto& [at,shore] : deckBeach) {
            auto* floor = map->GetCellAt(at.first,at.second);
            Check(map->IsFixedTerrainCell(at.first,at.second) && map->IsGreenGroundTile(floor) && floor->Level == 4,
                "all three lanes accept GreenTile while retaining the structural grade lock");
        }
        Check(surface->OverlayTypeIndex == MapGenBridgeTiles::PavedHighX && surface->OverlayData == 2,
            "elevated beach pass preserves the center deck overlay and frame");

        for (int x = 80; x <= 81; ++x) for (int y = 79; y <= 81; ++y) {
            auto* floor = map->GetCellAt(x,y);
            floor->IsoTileTypeIndex = map->WaterFillTile();
            floor->Height = floor->SlopeIndex = 0;
            floor->Level = 4;
        }
        auto lockedDeck = std::make_shared<TerrainReservations>(*map->frozenTerrainReservations_);
        lockedDeck->frames.insert({80,79});
        map->frozenTerrainReservations_ = lockedDeck;
        map->PlaceWaterDetailTile(map->waterTileIndex_,80 | (79 << 16),0,-1);
        Check(surface->IsoTileTypeIndex == map->WaterFillTile(),
            "a real fixed frame under the deck still prevents a multi-cell texture from partially stamping");
        map->PlaceWaterDetailTile(map->waterTileIndex_,80 | (80 << 16),0,-1);
        Check(surface->IsoTileTypeIndex == map->waterTileIndex_ && surface->Level == 4
            && surface->OverlayTypeIndex == MapGenBridgeTiles::PavedHighX && surface->OverlayData == 2,
            "same-grade smooth water can stamp beneath the elevated deck");
        map->frozenTerrainReservations_.reset();
        map->frozenHighwayPaving_.clear();
        surface->OverlayTypeIndex = -1;
        surface->IsoTileTypeIndex = map->clearTileIndex_;

        const XY seed{80,83}, routeCell{81,83}, farSide{82,83}, fillerCell{81,82};
        std::set<XY> reserved;
        for (int y = 82; y <= 84; ++y) for (int x = 79; x <= 83; ++x) {
            auto* cell = map->GetCellAt(x,y);
            cell->IsoTileTypeIndex = map->clearTileIndex_;
            cell->Height = cell->SlopeIndex = 0;
            cell->OverlayTypeIndex = -1;
            if (XY{x,y} != seed && XY{x,y} != farSide) reserved.emplace(x,y);
        }
        map->WorkAt(routeCell.first,routeCell.second).Byte(69) = 1;
        map->PlaceBlob(map->GetCellAt(seed.first,seed.second),map->sandTileIndex_,3,777,false,reserved);
        Check(map->GetCellAt(seed.first,seed.second)->IsoTileTypeIndex == map->sandTileIndex_
            && map->GetCellAt(fillerCell.first,fillerCell.second)->IsoTileTypeIndex == map->clearTileIndex_,
            "surface decoration grows on ordinary ground and leaves adjacent reserved cliff filler intact");
        Check(map->GetCellAt(farSide.first,farSide.second)->IsoTileTypeIndex == map->clearTileIndex_,
              "a fully protected strip stops the surface patch");

        map->GetCellAt(seed.first,seed.second)->IsoTileTypeIndex = map->clearTileIndex_;
        map->PlaceBlob(map->GetCellAt(seed.first,seed.second),map->sandTileIndex_,3,778,false,reserved,false,{routeCell});
        Check(map->GetCellAt(routeCell.first,routeCell.second)->IsoTileTypeIndex == map->sandTileIndex_
            && map->GetCellAt(farSide.first,farSide.second)->IsoTileTypeIndex == map->sandTileIndex_
            && map->GetCellAt(fillerCell.first,fillerCell.second)->IsoTileTypeIndex == map->clearTileIndex_
            && map->WorkAt(routeCell.first,routeCell.second).Byte(69) != 0,
            "surface decoration crosses a route without painting protected filler or clearing the route marker");
    }

    void BridgeRepairHutAccess()
    {
        using namespace MapGenConnections;
        for (int overlay : {92, 94, 96, 98}) {
            const auto end = LowBridgeRepairEnd({40, 40}, 4, overlay);
            const auto sites = BridgeRepairHutSites(end);
            std::set<XY> actual(sites.begin(), sites.end()), reference;
            const int dx = overlay == 92 ? 1 : overlay == 94 ? -1 : 0;
            const int dy = overlay == 98 ? 1 : overlay == 96 ? -1 : 0;
            for (int step : {0, 1, 2}) for (int lane : {-3, -2, 2, 3})
                reference.emplace(40 + dx * step + std::abs(dy) * lane, 40 + dy * step + std::abs(dx) * lane);
            Check(actual == reference, "each low bridge end offers exactly the twelve positions in the corrected example");
        }

        Snapshot scene;
        constexpr int rock = 200;
        scene.surfaceTerrains = std::make_shared<const SurfaceTerrains>(SurfaceTerrains{{{rock, 0}, 15}});
        for (int x = 36; x <= 45; ++x) for (int y = 36; y <= 45; ++y)
            scene.cells[{x, y}] = {0, 0, 4};
        for (int lane = -1; lane <= 1; ++lane) {
            auto& cell = scene.cells.at({40 + lane, 40});
            cell.overlay = 98;
            cell.overlayData = lane + 1;
        }
        const auto end = LowBridgeRepairEnd({40, 40}, 4, 98);
        const XY site{43, 41};
        const std::set<XY> blocked{{42, 41}, {43, 40}, {44, 41}, {43, 42}};
        Check(BridgeRepairHutGround(scene, site), "wheel-passable terrain can hold a repair hut");
        Check(BridgeRepairHutPath(scene, end, {site}, blocked).empty(), "an encircled shoulder cannot be reached by wheels");
        Check(!BridgeRepairHutPath(scene, end, {site}, {{43, 40}}).empty(), "wheel access can approach a shoulder by its open side");

        scene.cells.at(site).tile = rock;
        scene.bridgeRepairHuts = {site};
        Audit proof;
        AuditBridgeRepairHuts(scene, proof);
        Check(proof.Count("bridge_hut_ground") == 1, "an ordinary flat-looking cell with TMP Rock terrain is rejected");

        constexpr int shore = 201;
        auto& shoreShape = scene.shapes[shore];
        shoreShape.tile = shore;
        shoreShape.kind = Kind::Shore;
        shoreShape.width = 2;
        shoreShape.height = 1;
        shoreShape.frames = {{0, 0, 0, 0, 0, 14}, {1, 0, 1, 0, 0, 10}};
        scene.cells.at(site).tile = shore;
        scene.cells.at({44, 41}) = {shore, 1, 4};
        scene.foundations = {{site}};
        proof = {};
        AuditBridgeRepairHuts(scene, proof);
        Check(proof.HardErrors() == 0, "a wheel route reaches the Rough frame of a native shore");
        Check(!BridgeRepairHutGround(scene, {44, 41}), "the wet Beach frame of the same shore is not wheel terrain");
        auto raisedHut = scene;
        ++raisedHut.cells.at(site).level;
        Check(BridgeRepairHutGround(raisedHut, site) && BridgeRepairHutPath(raisedHut,end,site,{}).empty(),
            "a flat foundation must still be on the deck plane");
        Audit heightProof;
        AuditBridgeRepairHuts(raisedHut,heightProof);
        Check(heightProof.Count("bridge_hut_level") == 1, "the saved-map audit diagnoses a height mismatch");

        const XY apron{43, 42};
        scene.foundations = {{apron}};
        scene.bridgeRepairHuts.clear();
        Check(CheckScene(scene).Count("building_shore_apron") == 1, "ordinary buildings still leave the shore apron clear");
        scene.bridgeRepairHuts = {apron};
        Check(CheckScene(scene).Count("building_shore_apron") == 0, "a repair hut can use the wheel-passable apron");

        scene.cells.at({44, 41}) = {0, 0, 4};
        scene.cells.at(site) = {0, 0, 4, 1};
        scene.foundations = {{site}};
        scene.bridgeRepairHuts = {site};
        Check(!BridgeRepairHutPath(scene, end, {site}, {}).empty(), "a wheel route can traverse the compatible edge of a slope");
        Check(!BridgeRepairHutGround(scene, site) && CheckScene(scene).Count("building_surface") == 1,
            "a wheel-passable slope cannot support the repair hut foundation");
        proof = {};
        scene.foundations.clear();
        AuditBridgeRepairHuts(scene, proof);
        Check(proof.Count("bridge_hut_ground") == 1, "the hut audit also rejects a sloped site without a foundation record");
        scene.foundations = {{site}};
        scene.cells.at(site) = {rock, 0, 4};
        scene.surfaceTerrains = std::make_shared<const SurfaceTerrains>(SurfaceTerrains{{{rock, 0}, 14}});
        scene.surfaceRamps = std::make_shared<const SurfaceRamps>(SurfaceRamps{{{rock, 0}, 5}});
        Check(!BridgeRepairHutGround(scene, site) && CheckScene(scene).Count("building_surface") == 1,
            "a slope identified by its TMP subframe is rejected even when the stored ramp flag is zero");

        scene.cells.at(site) = {0, 0, 4};
        scene.foundations.clear();
        scene.terrainObjects = std::make_shared<const std::set<XY>>(blocked);
        proof = {};
        AuditBridgeRepairHuts(scene, proof);
        Check(proof.Count("bridge_hut_access") == 1, "the export audit detects a wheel-inaccessible hut on otherwise valid ground");
        scene.bridgeRepairHuts = {{44, 41}};
        proof = {};
        AuditBridgeRepairHuts(scene, proof);
        Check(proof.Count("bridge_hut_offset") == 1, "a hut four lanes from the center is outside the taught shoulder");
    }

    void BridgeRepairHutPairing()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(701, 0, 0);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 64;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "bridge hut pairing fixture initializes");
        for (int x = 60; x <= 66; ++x)
            for (int lane = -1; lane <= 1; ++lane) {
                auto* cell = map->GetCellAt(x, 60 + lane);
                cell->OverlayTypeIndex = x == 60 ? 94 : x == 66 ? 92 : 74;
                cell->OverlayData = lane + 1;
            }
        const std::array<BridgeRepairEnd, 2> ends{
            LowBridgeRepairEnd({60, 60}, 4, 94), LowBridgeRepairEnd({66, 60}, 4, 92)};
        const auto spans = BridgeRepairSpans(map->CaptureTerrainConnections());
        Check(spans.size() == 1 && spans.front()[0].center == ends[0].center && spans.front()[1].center == ends[1].center,
              "the current three-lane overlay joins these two terminal rows");

        const auto choose = [&](unsigned seed, const std::set<XY>& allowed) {
            for (const auto& hut : map->structures_)
                map->GetCellAt(hut.coords.X, hut.coords.Y)->AltFlags &= ~AltCellFlags_ContainsBuilding;
            map->structures_.clear();
            map->protectedLandRouteCells_.clear();
            map->config_.mapRngSeed = seed;
            std::set<XY> reserved;
            for (const auto& end : ends)
                for (const auto at : BridgeRepairHutSites(end))
                    if (!allowed.empty() && !allowed.count(at)) reserved.insert(at);
            map->PlaceBridgeRepairHuts(ends, reserved);
            return map->CaptureTerrainConnections().bridgeRepairHuts;
        };
        const XY first = ends[0].At(2, -3), opposite = ends[1].At(2, 3);
        const XY mirror = ends[1].At(2, -3), unrelated = ends[1].At(0, 2);
        Check(choose(10, {first, opposite, mirror, unrelated}) == std::vector<XY>{first, opposite},
              "central symmetry wins over nearer wheel-accessible alternatives");
        Check(choose(10, {first, mirror, unrelated}) == std::vector<XY>{first, mirror},
              "the perpendicular mirror wins where central symmetry cannot fit");
        Check(choose(10, {first, unrelated}) == std::vector<XY>{first, unrelated},
              "an asymmetric legal pair remains available");
        Check(choose(10, {first}) == std::vector<XY>{first},
              "an open shoulder receives a hut even with no legal site at the other end");
        std::set<std::vector<XY>> layouts;
        for (unsigned seed = 0; seed < 16; ++seed) {
            const auto huts = choose(seed, {});
            Check(huts.size() == 2 && huts[0].first + huts[1].first == 126
                  && huts[0].second + huts[1].second == 120, "open shoulders choose a centrally symmetric pair");
            layouts.insert(huts);
        }
        Check(layouts.size() > 1 && choose(7, {}) == choose(7, {}), "seeded selection varies and can be replayed");
    }

    void VerifyBridgeTravel(const MapGenConnections::Snapshot& intact, const MapGenConnections::Snapshot& broken,
        MapGenConnections::XY from, MapGenConnections::XY to)
    {
        using namespace MapGenConnections;
        const auto intactDecks = OverlayBridgeTravelSurfaces(intact);
        const auto brokenDecks = OverlayBridgeTravelSurfaces(broken);
        Check(std::equal(intactDecks.begin(), intactDecks.end(), brokenDecks.begin(), brokenDecks.end(),
            [](const auto& a, const auto& b) { return a.first == b.first && a.second.level == b.second.level; }),
            "bridge damage keeps all three travel lanes at the intact deck height");

        const auto occupied = BridgeRepairObstacles(intact);
        const int intactDistance = LandTravelDistance(intact, {from}, {to}, occupied, -1, intactDecks);
        Check(intactDistance > 0 && LandTravelDistance(broken, {from}, {to}, occupied, -1, brokenDecks) == intactDistance,
            "land travel across a broken bridge costs the same as across an intact bridge");
        const WheelNetwork intactWheels(intact, occupied, true);
        const WheelNetwork brokenWheels(broken, occupied, true);
        const int intactWheelDistance = intactWheels.DistanceAt(intactWheels.RoutesFrom(from), to);
        Check(intactWheelDistance > 0 && brokenWheels.DistanceAt(brokenWheels.RoutesFrom(from), to) == intactWheelDistance,
            "wheel routes across a broken bridge remain connected at the same distance");
    }

    void VerifyBridgeDamage(RandomMapGenerator& map, MapGenConnections::Snapshot scene,
        const std::array<MapGenConnections::BridgeRepairEnd, 2>& ends, bool elevated, bool paved)
    {
        using namespace MapGenConnections;
        const auto& firstEnd = ends[0];
        const auto& lastEnd = ends[1];
        const bool alongX = firstEnd.center.first != lastEnd.center.first;
        const int distance = alongX ? lastEnd.center.first - firstEnd.center.first : lastEnd.center.second - firstEnd.center.second;
        const int firstRow = elevated ? 2 : 1;
        const int lastRow = distance - firstRow;
        const int outerLane = elevated ? 0 : 1;
        const auto sites = BridgeRepairHutSites(firstEnd);
        const auto hut = std::find_if(scene.bridgeRepairHuts.begin(), scene.bridgeRepairHuts.end(), [&](XY at) {
            return std::find(sites.begin(), sites.end(), at) != sites.end();
        });
        Check(hut != scene.bridgeRepairHuts.end(), "the span has a repair hut on its first bank");
        if (hut == scene.bridgeRepairHuts.end()) return;
        scene.bridgeRepairHuts = {*hut};
        const auto live = [&](int row, int lane) {
            const auto at = firstEnd.At(-row, lane);
            return map.GetCellAt(at.first, at.second);
        };
        const auto restore = [&] {
            for (int row = firstRow; row <= lastRow; ++row)
                for (int lane = -outerLane; lane <= outerLane; ++lane) {
                    const auto& prior = scene.cells.at(firstEnd.At(-row, lane));
                    live(row, lane)->OverlayTypeIndex = prior.overlay;
                    live(row, lane)->OverlayData = static_cast<uint8_t>(prior.overlayData);
                }
        };
        const auto changedRows = [&] {
            std::vector<int> rows;
            for (int row = firstRow; row <= lastRow; ++row) {
                const auto& old = scene.cells.at(firstEnd.At(-row, 0));
                const auto* cell = live(row, 0);
                if (cell->OverlayTypeIndex != old.overlay || cell->OverlayData != old.overlayData) rows.push_back(row);
            }
            return rows;
        };

        const auto originalSeed = map.config_.mapRngSeed;
        const auto originalRandom = map.RNG();
        bool intact = false, damaged = false, multipleWorn = false;
        bool checkedGapRoutes = false, checkedLongGap = false;
        std::set<int> gapLengths;
        for (unsigned seed = 0; seed < 32; ++seed) {
            map.config_.mapRngSeed = seed;
            map.PlaceBridgeDamage(scene);
            const auto rows = changedRows();
            if (rows.empty()) { intact = true; continue; }
            const int shift = paved ? 131 : 0;
            int wornSections = 0, gapFirst = 0, gapFarEnd = 0;
            for (size_t i = 0; i < rows.size();) {
                const int first = rows[i++];
                int last = first;
                while (i < rows.size() && rows[i] == last + 1) last = rows[i++];
                const bool broken = elevated ? live(first, 0)->OverlayData == (alongX ? 8 : 16)
                    : live(first, 0)->OverlayTypeIndex == (alongX ? 82 : 90) + shift;
                const std::array<int, 3> pieces = elevated
                    ? (alongX ? (broken ? std::array<int, 3>{8, -1, 7} : std::array<int, 3>{5, 6, 4})
                              : (broken ? std::array<int, 3>{16, -1, 17} : std::array<int, 3>{13, 15, 14}))
                    : (alongX ? (broken ? std::array<int, 3>{82, 100, 81} : std::array<int, 3>{79, 80, 78})
                              : (broken ? std::array<int, 3>{90, 101, 91} : std::array<int, 3>{87, 89, 88}));
                const int length = last - first + 1;
                if (broken) {
                    Check(!gapFirst, "a generated bridge has at most one break");
                    Check(length >= 3, "a break has a nonempty gap between its two transitions");
                    gapLengths.insert(length - 2);
                    gapFirst = first + 1;
                    gapFarEnd = last;
                } else {
                    Check(length >= 2 && length <= 6, "each worn segment fits within six rows, including transitions");
                    ++wornSections;
                    damaged = true;
                }
                for (int row = first; row <= last; ++row) {
                    const int piece = row == first ? pieces[0] : row == last ? pieces[2] : pieces[1];
                    for (int lane = -outerLane; lane <= outerLane; ++lane) {
                        const auto* cell = live(row, lane);
                        const auto& old = scene.cells.at(firstEnd.At(-row, lane));
                        const int overlay = elevated ? (piece < 0 ? -1 : old.overlay) : piece + shift;
                        const int frame = elevated ? (std::max)(0, piece)
                            : (lane == 1 && piece != 100 && piece != 101 ? 0 : lane + 1);
                        Check(cell->OverlayTypeIndex == overlay && cell->OverlayData == frame,
                            "each lane has the same native overlay and frame as the example");
                        Check(cell->Level == old.level && cell->IsoTileTypeIndex == old.tile && cell->Height == old.sub,
                            "bridge damage preserves the underlying terrain");
                    }
                }
            }

            const bool longGap = gapFarEnd - gapFirst > 6;
            if ((gapFirst && !checkedGapRoutes) || (longGap && !checkedLongGap) || (wornSections > 1 && !multipleWorn)) {
                const auto result = map.CaptureTerrainConnections();
                const auto repairedSpans = BridgeRepairSpans(result);
                Check(std::any_of(repairedSpans.begin(), repairedSpans.end(), [&](const auto& span) {
                    return span[0].center == firstEnd.center && span[1].center == lastEnd.center;
                }), "the finished bridge still has the original repairable span");
                if (elevated) Check(MapGenConnections::Check(result).HardErrors() == 0,
                    "intentional elevated damage still passes the full native terrain audit");
                VerifyBridgeTravel(scene, result, firstEnd.center, lastEnd.center);
                if (elevated && gapFirst && !checkedGapRoutes) {
                    auto unpaired = result;
                    unpaired.cells.at(firstEnd.At(-gapFarEnd, 0)).overlayData = MapGenBridgeTiles::IntactHighFrame(alongX);
                    Check(!OverlayBridgeTravelSurfaces(unpaired).count(firstEnd.At(-gapFirst, 0)),
                        "an unpaired missing row is not projected as a valid elevated deck");
                }
                if (!elevated && gapFirst && !checkedGapRoutes) {
                    auto crossing = result;
                    crossing.cells.clear();
                    for (int row = 0; row <= distance; ++row) for (int lane = -1; lane <= 1; ++lane) {
                        const auto at = firstEnd.At(-row, lane);
                        crossing.cells.emplace(at, result.cells.at(at));
                    }
                    const auto from = firstEnd.center, to = lastEnd.center;
                    const WheelNetwork repairable(crossing), passable(crossing, {}, false, false);
                    Check(repairable.Component(from) >= 0 && repairable.Component(from) == repairable.Component(to)
                        && passable.Component(from) >= 0 && passable.Component(to) >= 0
                        && passable.Component(from) != passable.Component(to),
                        "a broken low deck only connects its banks when repairs are included");
                }
                checkedGapRoutes |= gapFirst != 0;
                checkedLongGap |= longGap;
                restore();
                map.PlaceBridgeDamage(scene);
                Check(changedRows() == rows, "bridge damage replays with the same seed");
                restore();
                auto noHut = scene;
                noHut.bridgeRepairHuts.clear();
                map.PlaceBridgeDamage(noHut);
                Check(changedRows().empty(), "the same seed leaves a span without a repair hut intact");
            }
            multipleWorn |= wornSections > 1;
            restore();
        }
        auto afterRandom = map.RNG(), beforeRandom = originalRandom;
        Check(afterRandom.Next() == beforeRandom.Next(), "bridge damage leaves the terrain RNG stream alone");
        Check(intact && damaged && gapLengths.size() > 1, "seeded rolls produce intact, damaged and variable-length broken spans");
        Check(multipleWorn, "a single bridge supports more than one separate worn segment");
        Check(checkedGapRoutes && checkedLongGap, "gaps longer than six rows can be generated at the intact travel distance");
        map.config_.mapRngSeed = originalSeed;
    }

    void RandomLowBridgeDamage()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(701, 0, 0);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 64;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "low bridge damage fixture initializes");
        for (const bool alongX : {true, false}) for (const bool paved : {false, true}) {
            constexpr int length = 14;
            const int entry = MapGenBridgeTiles::LowOverlay(alongX, 60, 0, length, paved);
            const int exit = MapGenBridgeTiles::LowOverlay(alongX, 60, length, length, paved);
            const auto firstEnd = LowBridgeRepairEnd({60, 60}, 4, entry);
            const auto lastEnd = LowBridgeRepairEnd(firstEnd.At(-length, 0), 4, exit);
            const auto hut = firstEnd.At(0, -2);
            map->CreateNeutralBridgeRepairHut({static_cast<int16_t>(hut.first), static_cast<int16_t>(hut.second)});
            std::vector<std::pair<MapCell*, int>> ground;
            for (int row = 0; row <= length; ++row) for (int lane = -1; lane <= 1; ++lane) {
                const auto at = firstEnd.At(-row, lane);
                auto* cell = map->GetCellAt(at.first, at.second);
                ground.emplace_back(cell, cell->IsoTileTypeIndex);
                if (row > 0 && row < length) cell->IsoTileTypeIndex = map->WaterFillTile();
                cell->OverlayTypeIndex = MapGenBridgeTiles::LowOverlay(alongX, 60, row, length, paved);
                cell->OverlayData = static_cast<uint8_t>(lane + 1);
            }
            VerifyBridgeDamage(*map, map->CaptureTerrainConnections(), {firstEnd, lastEnd}, false, paved);
            map->structures_.clear();
            map->GetCellAt(hut.first, hut.second)->AltFlags &= ~AltCellFlags_ContainsBuilding;
            for (const auto& [cell, tile] : ground) {
                cell->IsoTileTypeIndex = tile;
                cell->OverlayTypeIndex = -1;
                cell->OverlayData = 0;
            }
        }
    }

    void RandomHighBridgeDamage()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        Check(LoadWoodBridgeReference(*map) == 58, "both original elevated spans are loaded");
        const auto spans = BridgeRepairSpans(map->CaptureTerrainConnections());
        Check(spans.size() == 2, "both native elevated spans can be paired for damage");
        for (const auto& ends : spans) map->PlaceBridgeRepairHuts(ends);
        const auto scene = map->CaptureTerrainConnections();
        for (const auto& ends : spans) VerifyBridgeDamage(*map, scene, ends, true, false);
    }

    void UnbankedWaterPockets()
    {
        using namespace MapGenConnections;
        Snapshot scene;
        scene.beachTile = 493;
        constexpr int water = 316;
        constexpr int shore = 113;
        auto& detail = scene.shapes[water];
        detail.kind = Kind::Water;
        detail.slot = 3;
        detail.width = detail.height = 2;
        detail.frames = {{0, 0, 0, 0, 0, 9}, {1, 0, 1, 0, 0, 9},
            {0, 1, 2, 0, 0, 9}, {1, 1, 3, 0, 0, 9}};
        auto& bank = scene.shapes[shore];
        bank.kind = Kind::Shore;
        bank.width = bank.height = 1;
        bank.frames = {{0, 0, 0, 0, 0, 10}};
        const XY start{85, 95};
        for (int y = 94; y <= 98; ++y)
            for (int x = 84; x <= 88; ++x)
                scene.cells[{x, y}] = {493, 0, 4, 0, false, true};
        for (const auto& frame : detail.frames)
            scene.cells[{start.first + frame.x, start.second + frame.y}] = {water, frame.sub, 4};

        const auto broken = CheckScene(scene);
        Check(broken.Count("unbanked_water_pocket") == 1, "the four reported water subframes are one unbanked pocket");
        auto repaired = scene;
        Check(FillUnbankedWaterPockets(repaired, broken) == 4 && CheckScene(repaired).HardErrors() == 0,
              "filling retires the whole water image and restores the flat green surface");
        auto withBeach = scene;
        withBeach.cells.at({84, 95}) = {shore, 0, 4};
        Check(CheckScene(withBeach).Count("unbanked_water_pocket") == 0,
              "a native Beach neighbour preserves the water body");
        scene.cells.at({85, 96}).locked = true;
        Check(FillUnbankedWaterPockets(scene, broken) == 0, "a locked frame preserves the whole water image");
    }

    void DirtTrailRhythm()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,167676062u);LoadTheaterFixture(*map,0);
        map->terrainObjects_.clear();map->structures_.clear();
        for(int direction=0;direction<8;++direction) {
            ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=4;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=0;});
            const int dx=MapGenRoads::DX[direction],dy=MapGenRoads::DY[direction];
            const CellStruct start{static_cast<int16_t>(80-dx*22),static_cast<int16_t>(80-dy*22)},finish{static_cast<int16_t>(80+dx*22),static_cast<int16_t>(80+dy*22)};
            Check(map->BuildDirtTrail(start,finish),"a long trail in every heading can choose varied native lengths and corners");
            const auto stats=InspectRoadNetwork(*map);const auto audit=map->AuditTerrainConnections();
            Check(stats.repeatMax<=3 && stats.repeatWindows==0,"a sixteen-cell road window contains at most three copies of the same flat image");
            Check(stats.longest<=9 && audit.HardErrors()==0,"varied trails retain legal native ports, complete footprints and bounded straight runs");
            std::printf("ROAD-RHYTHM direction=%d images=%d repeat=%d hard=%d\n",direction,stats.images,stats.repeatMax,audit.HardErrors());
        }
    }

    void BridgePassingRoadReplay()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(167676062u);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen bridge/through-road layout initializes");LoadRampAttrs(*map);
        Check(ReplayConnectionState(*map,"MapGenerator/Tests/Fixtures/TrailRhythmBridgeCliff/167676062.state",true,true)==0,"the exact original missing bridge approach has legal terrain");
        const auto reached=[&]() {return map->IsDirtRoadTile(map->GetCellAt(125,89));};
        Check(!reached(),"the frozen negative control detects the passing road without a bridge branch");
        const auto before=InspectRoadNetwork(*map);map->ConnectDirtRoadNetwork(false);const auto after=InspectRoadNetwork(*map);
        Check(reached() && after.junctions>before.junctions,"the exact frozen upper bank gains a short branch from its passing road");
        const auto audit=map->AuditTerrainConnections();Check(audit.HardErrors()==0,"bridge branching preserves all native roads, slopes, shores and protected objects");
        WriteConnectionState(*map,"MapGenerator/Release/TrailRhythmBridgeCliffQA/bridge-replay.state");
        std::printf("BRIDGE-PASSING-REPLAY reached=%d junctions=%d/%d hard=%d\n",reached(),before.junctions,after.junctions,audit.HardErrors());
    }

    void TrailRhythmFeedbackMaps()
    {
        const char* destination=std::getenv("RMG_FEEDBACK_OUTPUT");
        const auto out=std::filesystem::path(destination?destination:"MapGenerator/Release/TrailRhythmBridgeCliffQA/Maps");
        std::filesystem::create_directories(out);
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        for(uint32_t seed:{167676062u,167676063u,167676064u}) {
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
            settings.MinTiberium=settings.MaxTiberium=1375;settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,94,38);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;
            cfg.landType=RmLandType::Inland;cfg.playerCount=2;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            cfg.global.waterAmount=cfg.waterAmount=38;cfg.global.cliffDensity=94;cfg.connectivity=96;cfg.oreDensity=1;cfg.SetEditorControls(82,50,true);
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"reported road-rhythm UI settings initialize");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();
            const auto name=std::to_string(seed);
            WriteConnectionState(*map,out/(name+"-regions.state"));
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();
            ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            const auto audit=map->AuditTerrainConnections();
            WriteConnectionState(*map,out/(name+".state"));std::ofstream(out/(name+".json"))<<audit.Json();
            std::ofstream dump(out/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            std::ofstream objects(out/(name+"-structures.txt"));
            for(const auto& o:map->structures_)objects<<o.coords.X<<' '<<o.coords.Y<<' '<<o.typeName<<'\n';
            const auto stats=InspectRoadNetwork(*map);
            Check(stats.repeatMax<=3,"the whole feedback map has no repeated flat road image more than three times in sixteen cells");
            std::printf("RHYTHM-MAP seed=%u images=%d junctions=%d longest=%d repeated=%d windows=%d hard=%d\n",seed,stats.images,stats.junctions,stats.longest,stats.repeatMax,stats.repeatWindows,audit.HardErrors());
            Check(audit.HardErrors()==0 && IncompleteStructuralImages(*map)==0,"every complete road-rhythm feedback map passes all terrain constraints");
        }
    }

    void DirtRoadMaps()
    {
        const char* output=std::getenv("RMG_TRAIL_OUTPUT");
        const auto out=std::filesystem::path(output?output:"MapGenerator/Release/TrailsContourOreQA/Maps");std::filesystem::create_directories(out);
        int roadMaps=0,rampRoads=0,bridgeEnds=0,nearBridge=0,junctionMaps=0;
        int oldComponents=0,newComponents=0,oldShort=0,newShort=0,oldCrowded=0,oldRoadCells=0,newRoadCells=0;
        int oldParallel=0,newParallel=0,oldPeak=0,newPeak=0;
        for(uint32_t seed:{869380406u,9137319u,44556677u,901317u}) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
            settings.MinTiberium=settings.MaxTiberium=1375;settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;
            cfg.landType=RmLandType::Inland;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.global.waterAmount=cfg.waterAmount=60;cfg.global.cliffDensity=100;cfg.connectivity=56;cfg.oreDensity=1;cfg.SetEditorControls(50,50,true);
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"integrated path map initializes");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();
            const auto start=GetTickCount64();ReplayLegacySurface(*map);const auto elapsed=GetTickCount64()-start;
            map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            const auto audit=map->AuditTerrainConnections();const auto name=std::to_string(seed);
            std::ofstream(out/(name+".json"))<<audit.Json();WriteConnectionState(*map,out/(name+".state"));
            std::ofstream dump(out/(name+".txt"));std::vector<CellStruct> roads;int slopes=0,pillars=0;
            ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';if(map->IsDirtRoadTile(c)){roads.push_back({static_cast<int16_t>(x),static_cast<int16_t>(y)});slopes+=c->SlopeIndex!=0;}});
            for(const auto&o:map->terrainObjects_) {
                Check(!map->IsDirtRoadTile(map->GetCellAt(o.coords.X,o.coords.Y)),"roads do not contain tree, rock or ore-pillar objects");
                if(o.typeName && std::string(o.typeName).find("TIBTRE")==0) {
                    ++pillars;for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){const auto*c=map->GetCellAt(o.coords.X+dx,o.coords.Y+dy);Check(c && ((dx || dy) ? map->ToTiberiumIdx(c->OverlayTypeIndex)>=0 : c->OverlayTypeIndex<0),"final mineral pillars remain inside the finished ore field with an empty center");}
                }
            }
            std::ofstream objects(out/(name+"-objects.json"));objects<<"{\"objects\":[";bool comma=false;
            for(const auto& o:map->terrainObjects_) {if(comma)objects<<',';comma=true;objects<<"["<<o.coords.X<<','<<o.coords.Y<<",\""<<(o.typeName?o.typeName:"")<<"\"]";}
            objects<<"],\"overlays\":[";comma=false;
            ForCells(*map,[&](MapCell*c,int x,int y){
                if(c->OverlayTypeIndex>=0){if(comma)objects<<',';comma=true;objects<<'['<<x<<','<<y<<','<<c->OverlayTypeIndex<<','<<int(c->OverlayData)<<']';}
                if(c->OverlayData==1 && (c->OverlayTypeIndex==92 || c->OverlayTypeIndex==94 || c->OverlayTypeIndex==96 || c->OverlayTypeIndex==98)){++bridgeEnds;int distance=1000;for(const auto p:roads)distance=(std::min)(distance,(std::max)(std::abs(p.X-x),std::abs(p.Y-y)));nearBridge+=distance<=7;std::printf("ROAD-BANK seed=%u at=(%d,%d) nearest=%d\n",seed,x,y,distance);}
            });objects<<"]}";
            roadMaps+=!roads.empty();rampRoads+=slopes;
            const auto network=InspectRoadNetwork(*map);junctionMaps+=network.junctions>0;
            Check(network.longest<=9,"complete maps retain the nine-cell maximum road direction run");
            Check(network.crowded==0,"complete maps contain no squeezed parallel road stretches away from real junctions");
            std::printf("ROAD-FINAL-NETWORK seed=%u junctions=%d components=%d largest=%d/%d longest=%d\n",seed,network.junctions,network.components,network.largest,network.images,network.longest);
            std::printf("ROAD-SEPARATION seed=%u crowded=%d short-components=%d\n",seed,network.crowded,network.shortComponents);
            std::printf("ROAD-LOCAL seed=%u parallel=%d nearby-components=%d peak-cells=%d images=%d\n",seed,network.parallelClose,network.nearbyComponents,network.peakCells,network.images);
            Check(audit.HardErrors()==0,"the complete new road map passes every terrain and road constraint");
            std::printf("DIRT-ROAD-MAP seed=%u roads=%zu road-slopes=%d pillars=%d lat-ms=%llu hard=%d\n",seed,roads.size(),slopes,pillars,elapsed,audit.HardErrors());
            const auto published=std::filesystem::path("MapGenerator/Tests/Fixtures/RoadNetworkPublished")/(name+".state");
            if(std::filesystem::exists(published)) {
                ReplayConnectionState(*map,published,true,true);const auto previous=InspectRoadNetwork(*map);
                int previousCells=0;ForCells(*map,[&](MapCell*c,int,int){previousCells+=map->IsDirtRoadTile(c);});
                oldComponents+=previous.components;newComponents+=network.components;oldShort+=previous.shortComponents;newShort+=network.shortComponents;
                oldCrowded+=previous.crowded;oldRoadCells+=previousCells;newRoadCells+=static_cast<int>(roads.size());
                std::printf("ROAD-STYLE-COMPARE seed=%u components=%d/%d short=%d/%d crowded=%d/%d cells=%d/%zu\n",seed,previous.components,network.components,previous.shortComponents,network.shortComponents,previous.crowded,network.crowded,previousCells,roads.size());
            }
            const auto local=std::filesystem::path("MapGenerator/Tests/Fixtures/LocalTrailDetail")/(name+"-roads.state");
            if(std::filesystem::exists(local)) {
                ReplayConnectionState(*map,local,true,true);const auto old=InspectRoadNetwork(*map);
                oldParallel+=old.parallelClose;newParallel+=network.parallelClose;oldPeak+=old.peakCells;newPeak+=network.peakCells;
                std::printf("ROAD-LOCAL-COMPARE seed=%u parallel=%d/%d nearby=%d/%d peak=%d/%d images=%d/%d\n",seed,old.parallelClose,network.parallelClose,old.nearbyComponents,network.nearbyComponents,old.peakCells,network.peakCells,old.images,network.images);
            }
        }
        Check(roadMaps==4 && rampRoads>0,"paths appear on all exploration maps and really use slope art");
        Check(junctionMaps>0,"complete maps use native branching junctions to join actual routes");
        Check(oldComponents>0 && newComponents<oldComponents,"the same four terrains contain fewer independent road fragments");
        Check(newShort<oldShort && oldCrowded>0,"short isolated tracks decrease and the published squeezed-road counterexample is detected");
        Check(newRoadCells>=oldRoadCells*.75,"road continuity improves while retaining at least three quarters of the actual road coverage");
        Check(oldParallel>0 && newParallel<oldParallel*.7 && newPeak<=oldPeak,"the unchanged local-density samples have fewer nearby parallel runs without increasing aggregate peak density");
        Check(bridgeEnds==0 || nearBridge*2>=bridgeEnds,"most bridge banks receive nearby legal paths");
        std::printf("ROAD-MAPS maps=%d slope-cells=%d bridge-banks=%d/%d\n",roadMaps,rampRoads,nearBridge,bridgeEnds);
    }

    void WideContoursAndLakes()
    {
        std::vector<MapGenContours::Point> arc;for(int x=0;x<=20;++x)arc.emplace_back(x,0);
        int broad=0,backward=0;
        for(uint32_t seed=0;seed<128;++seed) {
            const auto path=MapGenContours::Reroute(arc,MapGenHills::Hash(seed,91,0),true);
            int side=0,reverse=0;for(size_t k=0;k<path.size();++k){side=(std::max)(side,std::abs(path[k].second));if(k)reverse+=path[k].first<path[k-1].first;}
            broad+=side>4;backward+=reverse>3;
        }
        Check(broad>30 && backward>20,"doubled contour limits actually admit wider lateral and reverse excursions");
        int changed=0;
        for(uint32_t seed:{5u,42u,913u}) {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,seed);LoadTheaterFixture(*map,0);
            const int cx=map->size_.mapWidth,cy=map->size_.mapHeight;
            // The raw lake fills individual cells. WaterSet's first tile
            // is a multi-cell image, so it needs a different frame per cell.
            ForCells(*map,[&](MapCell* cell,int x,int y) {
                const bool water = (x-cx)*(x-cx)+(y-cy)*(y-cy) < 24*24;
                cell->IsoTileTypeIndex = water ? map->WaterFillTile() : 0;
                cell->Level = map->baseLevel_;
                cell->Height = cell->SlopeIndex = 0;
                map->WorkAt(x,y).data[14] = water ? 7 : 0;
            });
            std::vector<std::pair<MapCell*,MapCell>> original;ForCells(*map,[&](MapCell*c,int,int){original.emplace_back(c,*c);});
            std::vector<WorkCell> work(map->workCells_,map->workCells_+map->size_.workSide*map->size_.workSide);const auto rng=map->RNG();
            const auto dump=[&](const char* suffix){std::ofstream out("MapGenerator/Release/TrailsContourOreQA/lake-"+std::to_string(seed)+suffix+".txt");ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});};
            dump("-input");
            const bool baseValid = map->BuildWaterShore(7,0,true);
            map->PrepareWaterShores();
            dump("-old");
            std::vector<uint8_t> before;
            before.reserve(original.size());
            for (const auto& entry : original) before.push_back(map->IsRiverFallWater(entry.first));
            for (const auto& [cell, value] : original) *cell = value;
            std::copy(work.begin(),work.end(),map->workCells_);
            map->rng_ = rng;
            const bool variedValid = map->BuildWaterShore(7,0,true);
            map->PrepareWaterShores();
            const bool varied = map->VaryNaturalShore(7);
            changed += varied;
            // A different TMP frame can occupy the same bank. Measure both
            // directions of change by the actual wet/dry terrain cells.
            int widened = 0, reclaimed = 0;
            for (size_t i = 0; i < original.size(); ++i) {
                const bool wet = map->IsRiverFallWater(original[i].first);
                widened += wet && !before[i];
                reclaimed += !wet && before[i];
            }
            Check(widened >= 10 && reclaimed >= 10,"varied lakes add both water inlets and dry headlands");
            const auto audit = map->AuditTerrainConnections();
            Check(std::any_of(audit.pieces.begin(),audit.pieces.end(),[&](const auto& piece) {
                return piece.complete && MapGenPathStyle::IsShoreOffset(piece.tile-map->shorePieces_+1);
            }),"the varied lake still uses native diagonal shore offsets");
            Check(audit.HardErrors() == 0,"the native shore path reordering passes every actual image and port constraint");
            dump("-new");
            std::printf("LAKE-SHAPE seed=%u original=%d varied=%d widened=%d reclaimed=%d hard=%d\n",
                seed,baseValid,variedValid,widened,reclaimed,audit.HardErrors());
            Check(baseValid && varied && variedValid,"the actual shore tile solver accepts varied lake boundaries");
        }
        Check(changed>=1,"lake boundaries reuse the wider cliff detour generator");
        std::printf("WIDE-CONTOURS lateral=%d reverse=%d lakes=%d\n",broad,backward,changed);
    }

    void ContourPathControls()
    {
        std::vector<MapGenContours::Point> arc;for(int x=0;x<=12;++x)arc.emplace_back(x,0);
        Check(MapGenContours::StraightReach({{0,0},{2,0},{2,0},{4,0},{6,0},{8,0}})==8,"wide tiles and intervening caps count by actual geometric reach");
        std::vector<MapGenContours::Point> diagonal{{0,0}};for(int i=0;i<7;++i){diagonal.emplace_back(i+1,i);diagonal.emplace_back(i+1,i+1);}
        Check(MapGenContours::StraightReach(diagonal)==7,"alternating single-cell edges still count as one long diagonal direction");
        int hooks=0,paths=0;
        for(uint32_t seed=0;seed<64;++seed)for(bool back:{false,true}) {
            const auto path=MapGenContours::Reroute(arc,MapGenHills::Hash(seed,91,0),back);if(path.empty())continue;++paths;
            Check(path.front()==arc.front() && path.back()==arc.back(),"a contour detour preserves both exact connection endpoints");
            std::set<MapGenContours::Point> seen;int reverse=0,run=0,maxRun=0,lastX=0,lastY=0;
            for(size_t i=0;i<path.size();++i) {
                Check(seen.insert(path[i]).second,"a contour path never intersects itself or immediately doubles back");if(!i)continue;
                const int dx=path[i].first-path[i-1].first,dy=path[i].second-path[i-1].second;
                Check(std::abs(dx)+std::abs(dy)==1,"contour connections remain unit grid edges");reverse+=dx<0;
                if(dx==lastX && dy==lastY)++run;else{run=1;lastX=dx;lastY=dy;}maxRun=(std::max)(maxRun,run);
            }
            Check((back?(reverse>=2 && reverse<=6):reverse==0) && maxRun<=6,"the detour has one bounded reverse leg and no long straight leg");hooks+=reverse;
        }
        Check(paths>30 && hooks>10,"legal contour candidates include real bounded reverse hooks across deterministic seeds");
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,42);LoadTheaterFixture(*map,0);
        auto fall = MakeFrozenRiverFall();
        if (fall) {
            using F = FrozenRiverFall;
            RandomMapGenerator::RiverFallPlan plan;
            const bool surveyed = fall->PlanRiverFall(F::upper, plan);
            Check(surveyed, "the waterfall reserves its inlet, mouth and bearing surface");
            if (surveyed) {
                for (const auto at : plan.raised)
                    fall->GetCellAt(at.first, at.second)->Level = plan.low + 4;
                const size_t required = plan.raised.size();
                const bool stamped = fall->BuildRiverFallMouth(F::upper, plan.low);
                Check(stamped, "the mandatory support can carry the whole native waterfall");
                if (stamped) {
                    fall->ExtendRiverFallHighland(F::upper, plan, nullptr, F::salt);
                    int outward = 0;
                    for (const auto [x,y] : plan.raised) {
                        int nearest = 160;
                        for (const auto [rx,ry] : plan.upstream)
                            nearest = (std::min)(nearest, (std::max)(std::abs(x - rx), std::abs(y - ry)));
                        outward = (std::max)(outward, nearest);
                    }
                    Check(plan.raised.size() > required + 100 && outward > 15,
                        "a broad dry highland can extend beyond the former fixed riverside band");
                    std::printf("WATERFALL-HIGHLAND-TEST required=%zu added=%zu extent=%d\n",
                        required, plan.raised.size() - required, outward);
                }
            }
        }
        map->config_.withTechBuildings=false;const auto fingerprint=Fingerprint(*map);const auto rng=map->RNG();map->AddTechBuildings();
        auto actual=map->RNG(),expected=rng;
        Check(map->structures_.empty() && fingerprint==Fingerprint(*map) && actual.Next()==expected.Next(),"disabled technology buildings leave no invisible foundation reservation");
        const auto at=CellStruct{static_cast<int16_t>(map->size_.mapWidth),static_cast<int16_t>(map->size_.mapHeight)};
        map->CreateNeutralBridgeRepairHut(at);
        Check(map->structures_.size()==1 && map->structures_[0].ShouldExport(false),"a bridge repair hut still generates and exports with technology buildings disabled");
        std::printf("CONTOUR-PATH candidates=%d hooks=%d\n",paths,hooks);
    }

    void EditorControlFinalMaps()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const char* editorOutput=std::getenv("RMG_EDITOR_OUTPUT");
        const auto output=root/(editorOutput?editorOutput:"MapGenerator/Release/SlopeContourQA/Maps");
        std::filesystem::create_directories(output);
        struct Example {uint32_t seed;int width,height,water,slopes,ore;bool tech;};
        for(const auto f:{Example{38347937u,80,80,100,0,0,false},Example{869380406u,100,150,60,100,0,false},
                         Example{3637062u,100,150,50,50,50,true},Example{37684046u,100,150,60,75,50,true}}) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
            settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);
            settings.MinTiberium=settings.MaxTiberium=f.ore*55/2;map->SetSettings(settings);
            auto cfg=Config(mix(f.seed^0xB7E15162u),0,100,f.water);cfg.global=map->RollGlobalOptions(mix(f.seed^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;
            cfg.overrideMapWidth=f.width;cfg.overrideMapHeight=f.height;cfg.landType=RmLandType::Inland;cfg.global.waterAmount=cfg.waterAmount=f.water;cfg.global.cliffDensity=100;cfg.connectivity=56;cfg.oreDensity=1;
            cfg.SetEditorControls(f.slopes,50,f.tech);
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"editor control combination initializes through the shared UI parameter conversion");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();map->RecalculateCellAttributes();
            map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            const auto audit=map->AuditTerrainConnections();const auto name=std::to_string(f.seed)+"-s"+std::to_string(f.slopes);
            std::ofstream(output/(name+".json"))<<audit.Json();WriteConnectionState(*map,output/(name+".state"));
            {std::ofstream out(output/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
            int huts=0,technology=0;
            for(const auto& structure:map->structures_) {
                if(structure.purpose==MapStructurePurpose::BridgeRepair){++huts;Check(structure.ShouldExport(f.tech),"every real bridge hut survives the editor export policy");}
                else ++technology;
            }
            if(!f.tech)Check(technology==0,"technology disabled means no hidden buildings or foundations are generated");
            bool lowBridge=false;ForCells(*map,[&](MapCell*c,int,int){const int o=c->OverlayTypeIndex;lowBridge|=c->OverlayData==1 && (o==92 || o==94 || o==96 || o==98);});
            if(lowBridge)Check(huts>0,"ordinary bridges retain repair huts even when technology and ore are disabled");
            Check(std::abs(map->VegetationPercent()-30)<.00001,"UI vegetation fifty is mapped once to internal density thirty");
            Check(audit.HardErrors()==0 && IncompleteStructuralImages(*map)==0,"the complete UI control combination passes all terrain constraints");
            std::printf("EDITOR-CONTROLS seed=%u slopes=%d tech=%d ore=%d huts=%d hard=%d\n",f.seed,f.slopes,f.tech,f.ore,huts,audit.HardErrors());
        }
    }

    void OrganicHillConstraints()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,7319u);LoadTheaterFixture(*map,0);
        const int side=map->size_.workSide,x=map->size_.mapWidth,y=map->size_.mapHeight;
        const auto reset=[&]() {map->terrainObjects_.clear();map->structures_.clear();map->decorativeTerrain_.clear();map->hillFlatLevels_.clear();map->startHillFlats_.clear();ForCells(*map,[&](MapCell*c,int xx,int yy){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=4;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(xx,yy).Byte(69)=map->WorkAt(xx,yy).Byte(71)=0;});};
        reset();
        const auto vertex=[&](int vx,int vy){const int peak=(std::max)(0,2-std::abs(vx-x)-std::abs(vy-y));const int saddle=(vx==x+7 && vy==y+7) || (vx==x+8 && vy==y+8);return 4+(std::max)(peak,saddle);};
        ForCells(*map,[&](MapCell*c,int xx,int yy) {
            const int z[4]={vertex(xx,yy),vertex(xx+1,yy),vertex(xx+1,yy+1),vertex(xx,yy+1)};
            c->Level=(std::min)({z[0],z[1],z[2],z[3]});
            for(int slope=0;slope<19;++slope){c->SlopeIndex=slope;bool match=true;for(int k=0;k<4;++k)match&=CornerHeight(c,k)==z[k];if(match)break;}
            c->IsoTileTypeIndex=c->SlopeIndex?map->rampBaseIndex_+c->SlopeIndex-1:0;
        });
        auto good=map->CaptureTerrainConnections();Check(MapGenConnections::Check(good).HardErrors()==0,"actual diagonal and saddle slope patterns form a complete legal shared-vertex surface");
        auto broken=good;broken.cells.at({x,y}).level++;
        Check(MapGenConnections::Check(broken).Count("ordinary_slope_edge")>0,"the complete-map checker rejects a detached ordinary slope corner");
        broken=good;broken.cells.at({x,y}).ramp=0;
        Check(MapGenConnections::Check(broken).Count("ordinary_slope_art")>0,"the checker rejects a TMP and SlopeIndex disagreement");
        broken=good;broken.cells.at({x,y}).level=12;
        Check(MapGenConnections::Check(broken).Count("ordinary_slope_height")>0,"the checker rejects a legal slope pattern whose upper corner exceeds the height limit");
        broken=good;broken.foundations={{{x,y},{x+1,y}}};
        Check(MapGenConnections::Check(broken).Count("building_surface")>0,"a building foundation cannot occupy a slope even if surrounding corners match");
        reset();good=map->CaptureTerrainConnections();good.foundations={{{x,y},{x+1,y}}};good.cells.at({x+1,y}).level++;
        Check(MapGenConnections::Check(good).Count("building_height")>0,"all cells of each building foundation have the same height");
        std::set<int> areas;std::set<std::string> outlines;int tight=0,irregular=0,maxDistance=0;
        for(uint32_t seed=1;seed<=24;++seed) {
            reset();map->config_.mapRngSeed=seed;
            map->RecordPlacedBuilding({static_cast<int16_t>(x),static_cast<int16_t>(y)},"CAAIRP",3,3);
            const auto random=map->RNG();map->PrepareOrganicBuildingFlats();
            std::set<std::pair<int,int>> selected;std::string shape;int l=10000,t=10000,r=0,b=0;
            ForCells(*map,[&](MapCell*c,int xx,int yy){if(map->hillFlatLevels_[xx+side*yy]<0)return;selected.emplace(xx,yy);shape+=std::to_string(xx-x)+","+std::to_string(yy-y)+";";l=(std::min)(l,xx);t=(std::min)(t,yy);r=(std::max)(r,xx);b=(std::max)(b,yy);const int d=(std::max)({x-xx,xx-x-2,y-yy,yy-y-2,0});maxDistance=(std::max)(maxDistance,d);Check(d<=5,"random building clearings stay within five cells of the real foundation");Check(!c->SlopeIndex && c->Level==4,"every reserved building clearing starts on its foundation's plane");});
            areas.insert(static_cast<int>(selected.size()));outlines.insert(shape);tight+=selected.size()==9;irregular+=selected.size()!=static_cast<size_t>((r-l+1)*(b-t+1));
            std::vector<std::pair<int,int>> flood{{x,y}};selected.erase({x,y});for(size_t q=0;q<flood.size();++q)for(const auto&d:std::vector<std::pair<int,int>>{{1,0},{-1,0},{0,1},{0,-1}}){const auto at=std::make_pair(flood[q].first+d.first,flood[q].second+d.second);if(selected.erase(at))flood.push_back(at);}
            Check(selected.empty(),"each random clearing is connected to its complete foundation");
            auto actual=map->RNG(),expected=random;Check(actual.Next()==expected.Next(),"building clearing shapes preserve the terrain random stream");
            if(seed<=4){map->GenerateOrganicHills();CheckMicroSlopeVertices(*map);ForCells(*map,[&](MapCell*c,int,int){if(c->AltFlags&AltCellFlags_ContainsBuilding)Check(c->Level==4 && !c->SlopeIndex,"every actual foundation remains flat through ordinary hill generation");});Check(map->AuditTerrainConnections().HardErrors()==0,"random clearings meet their surrounding ordinary slopes legally");}
        }
        Check(areas.size()>=4 && outlines.size()>=8 && tight>0 && irregular>0 && maxDistance>=4,"technology clearings mix tight and wide irregular spaces across deterministic seeds");
        std::printf("ORGANIC-CLEARINGS areas=%zu outlines=%zu tight=%d irregular=%d reach=%d\n",areas.size(),outlines.size(),tight,irregular,maxDistance);
        reset();map->startingPointCount_=1;map->waypoints_.assign(1,CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)});map->startingPoints_.assign(1,StartingPointRecord{0,map->waypoints_[0]});
        map->PaintStartingPointTerrain();int protectedCells=0;for(uint8_t mark:map->startHillFlats_)protectedCells+=mark!=0;
        Check(protectedCells==400,"the original starting-point flood retains all four hundred protected cells");map->GenerateOrganicHills();
        ForCells(*map,[&](MapCell*c,int xx,int yy){if(map->startHillFlats_[xx+side*yy])Check(c->Level==4 && !c->SlopeIndex,"ordinary hills preserve the entire original starting-point flat area");});
        Check(map->AuditTerrainConnections().HardErrors()==0,"starting-point flats connect legally to their surrounding hills");
        for(int level:{0,12}) {
            reset();map->startingPoints_.clear();map->config_.slopeDensity=100;
            ForCells(*map,[&](MapCell*c,int,int){c->Level=level;});
            map->GenerateOrganicHills();CheckHeightRange(*map);
            Check(map->AuditTerrainConnections().HardErrors()==0,"signed ordinary relief stays legal at both absolute elevation limits");
        }
    }

    void NaturalMicroCliffs()
    {
        std::set<std::string> outlines;
        for(int theater:TestTheaters())
        for(int kind=0;kind<2;++kind)
        for(uint32_t seed=0;seed<8;++seed)
        {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,42,theater);LoadTheaterFixture(*map,theater);
            const int x=map->size_.mapWidth,y=map->size_.mapHeight;
            ForCells(*map,[&](MapCell*c,int,int){c->Level=4;c->IsoTileTypeIndex=0;c->SlopeIndex=0;c->Height=0;});
            map->baseLevel_=0;
            if(kind==1) {
                Check(!map->PlaceDecorativeTerrain(x,y,kind,seed),"a new map must earn its first pit allowance");
                map->decorativeHighlands_=3;
            }
            Check(map->PlaceDecorativeTerrain(x,y,kind,seed),"rounded micro cliff or pit can be placed");
            int floor=0,backJoins=0,area=0,l=10000,t=10000,r=0,b=0;std::string outline;
            ForCells(*map,[&](MapCell*c,int cx,int cy){
                if(c->Level!=(kind?0:8))return;
                ++area;l=(std::min)(l,cx);t=(std::min)(t,cy);r=(std::max)(r,cx);b=(std::max)(b,cy);
                outline+=std::to_string(cx-x)+","+std::to_string(cy-y)+";";
                const int slot=c->IsoTileTypeIndex-map->shoreTileIndex_+1;
                floor+=map->IsPlaceholderTile(c);(void)slot;
            });
            outlines.insert(outline);
            Check(area<(r-l+1)*(b-t+1),"micro cliffs and pits have a nonrectangular contour");
            Check(floor>=2,"every micro structure retains actual flat interior ground");
            if(kind) {ForCells(*map,[&](MapCell*c,int,int){backJoins+=c->IsoTileTypeIndex==map->shoreTileIndex_+33;});
                Check(backJoins>0,"pit continuous inner back edge uses C34 in the reference connection logic");}
            const auto before=Fingerprint(*map);map->RecalculateCellAttributes();
            Check(Fingerprint(*map)==before,"all natural micro subframes and levels survive recalculation");
            map->FinalTerrainAudit();Check(map->terrainAudit_.cliffPartial==0,"natural micro cliffs contain complete art");
        }
        Check(outlines.size()>=8,"micro cliff heights have many distinct rounded outlines");
    }

    void IslandSpacingAndBridgeEnds()
    {
        for(int theater:TestTheaters()) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,42,theater);
            const int x=map->size_.mapWidth,y=map->size_.mapHeight;
            ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=map->waterTileIndex_+8;c->Height=0;c->SlopeIndex=0;c->Level=0;});
            Check(map->PlaceDecorativeTerrain(x,y,2,42),"spacing test places the first real island");
            const auto before=Fingerprint(*map);const auto rng=map->RNG();
            for(const auto d:{std::pair<int,int>{20,0},{-20,0},{0,20},{0,-20},{20,20}})
                Check(!map->PlaceDecorativeTerrain(x+d.first,y+d.second,2,42),"an island inside the thirty-cell radius is rejected");
            Check(before==Fingerprint(*map),"spacing rejection preserves every original island and sea frame");
            R250Random a=rng,b=map->RNG();Check(a.Next()==b.Next(),"island spacing preserves main random stream");
            bool placed=false;for(uint32_t variant=1;variant<=30 && !placed;++variant)placed=map->PlaceDecorativeTerrain(x+45,y,2,variant);
            Check(placed,"distant islands remain possible");
        }
        for(bool vertical:{false,true}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);Prepare(*map,42);
            const int x=map->size_.mapWidth,y=map->size_.mapHeight;
            const auto point=[&](int a,int b){return CellStruct{static_cast<int16_t>(x+(vertical?b:a)),static_cast<int16_t>(y+(vertical?a:b))};};
            int beachTile=-1,beachSub=-1,dryTile=-1,drySub=-1;
            for(int tile=map->shorePieces_;tile<map->shorePieces_+40;++tile)for(size_t sub=0;sub<map->tileCellAttrs_[tile].size();++sub) {
                const auto&f=map->tileCellAttrs_[tile][sub];if(!f.hasFrame)continue;
                const int land=map->LandTypeFromTerrainType(f.terrainType);
                if(land==6){beachTile=tile;beachSub=static_cast<int>(sub);}
                if(land==7){dryTile=tile;drySub=static_cast<int>(sub);}
            }
            Check(beachTile>=0 && dryTile>=0,"real shore frames distinguish beach from dry sand");
            ForCells(*map,[&](MapCell*c,int cx,int cy){const int a=vertical?cy-y:cx-x;
                c->IsoTileTypeIndex=std::abs(a)<=1?map->waterTileIndex_+8:0;c->Height=0;c->SlopeIndex=0;c->Level=0;c->OverlayTypeIndex=-1;c->AltFlags=0;});
            const auto from=point(-4,0),edge=point(-4,0);auto*c=map->GetCellAt(edge.X,edge.Y);
            c->IsoTileTypeIndex=beachTile;c->Height=static_cast<uint8_t>(beachSub);c->LandType=0;
            const int dx=vertical?0:1,dy=vertical?1:0;
            Check(!map->BridgeEndsOnLand(from.X,from.Y,dx,dy,8),"one beach lane rejects the three-cell bridge endpoint even with stale cached land type");
            c->IsoTileTypeIndex=dryTile;c->Height=static_cast<uint8_t>(drySub);c->LandType=6;
            Check(map->BridgeEndsOnLand(from.X,from.Y,dx,dy,8),"dry shore sand remains a legal bridge endpoint despite stale cached land type");
            c->IsoTileTypeIndex=beachTile;c->Height=static_cast<uint8_t>(beachSub);
            map->PlaceLowBridges();int ends=0;
            ForCells(*map,[&](MapCell*end,int,int){if(end->OverlayTypeIndex!=92 && end->OverlayTypeIndex!=94 && end->OverlayTypeIndex!=96 && end->OverlayTypeIndex!=98)return;
                ++ends;const auto*f=map->TileCellAttrAt(end->IsoTileTypeIndex,end->Height);const int land=f?map->LandTypeFromTerrainType(f->terrainType):end->LandType;
                Check(land!=2 && land!=6,"all three lanes at both stamped bridge ends avoid water and beach");});
            Check(ends>0,"stricter bridge endpoints still produce a bridge across disconnected banks");
            Check(c->OverlayTypeIndex!=92 && c->OverlayTypeIndex!=94 && c->OverlayTypeIndex!=96 && c->OverlayTypeIndex!=98,"the beach cell is covered by the interior deck or bypassed, never an endpoint");
            std::vector<std::tuple<MapCell*, int, int, int>> underDeck;
            ForCells(*map, [&](MapCell* cell, int, int) {
                if (cell->OverlayTypeIndex >= 74 && cell->OverlayTypeIndex <= 101 && map->IsWaterTile(cell))
                    underDeck.emplace_back(cell, cell->OverlayTypeIndex, cell->OverlayData, cell->Level);
            });
            Check(!underDeck.empty(), "the low bridge spans ordinary water");
            map->DecorateWaterTiles();
            for (const auto& sample : underDeck) {
                const auto* cell = std::get<0>(sample);
                Check(map->IsWaterTile(cell) && cell->IsoTileTypeIndex != map->WaterFillTile(),
                      "the water under each low bridge lane receives final water art");
                Check(cell->OverlayTypeIndex == std::get<1>(sample) && cell->OverlayData == std::get<2>(sample)
                      && cell->Level == std::get<3>(sample), "water art preserves the bridge overlay and plane");
            }
        }
    }

    void BridgeBankAreaThreshold()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map,42);
        LoadTheaterFixture(*map,0);
        map->config_.connectivity = 100;
        const int x = map->size_.mapWidth, y = map->size_.mapWidth;
        ForCells(*map,[&](MapCell* cell,int cx,int cy) {
            const int dx = cx-x, dy = cy-y;
            const bool island = dx >= -4 && dx <= 5 && dy >= -4 && dy <= 5 && (dx != 5 || dy != 5);
            const bool moat = dx >= -9 && dx <= 10 && dy >= -9 && dy <= 10;
            cell->IsoTileTypeIndex = moat && !island ? map->WaterFillTile() : 0;
            cell->Level = cell->Height = cell->SlopeIndex = 0;
            cell->OverlayTypeIndex = -1;
            cell->AltFlags = 0;
        });
        auto scene = map->CaptureTerrainConnections();
        auto banks = map->MeasureBridgeBanks(scene);
        Check(banks.Area({x,y}) == 99, "the island has 99 cells of linked ground");
        Check(map->BridgeEndsOnLand(x,y,1,0,1), "all three flat bridge landing lanes are initially open");
        // The back of a four-level cliff can cover one landing cell while
        // leaving the end overlay and its other lanes on open dry ground.
        auto* cliff = map->GetCellAt(x+3,y+1);
        const auto original = *cliff;
        cliff->IsoTileTypeIndex = map->shoreTileIndex_+24;
        cliff->Level = 4;
        Check(!map->BridgeEndsOnLand(x,y,1,0,1), "a flat but hidden lane cannot host a low bridge landing");
        *cliff = original;
        const auto bridgeCount = map->SurveyLowBridges().size();
        Check(bridgeCount > 0, "the 99-cell island has geometrically valid bridge candidates");
        const RandomMapGenerator::HighwayOpenEnd departure{{x+1,y},0,map->pavedRoadEndsIndex_};
        constexpr auto paved = RandomMapGenerator::LowBridgeApproach::Paved;
        const auto key = [](const auto& site) {
            return std::make_tuple(site.x,site.y,site.dx,site.dy,site.length,site.level);
        };
        std::vector<std::tuple<int,int,int,int,int,int>> separate, shared;
        for (int lane=-2; lane<=2; ++lane) {
            auto shifted = departure;
            shifted.at.second += lane;
            for (const auto& site : map->SurveyLowBridges(true,paved,&scene,nullptr,&shifted))
                separate.push_back(key(site));
        }
        for (const auto& site : map->SurveyLowBridges(true,paved,&scene,nullptr,&departure,2))
            shared.push_back(key(site));
        Check(!separate.empty() && separate == shared,
            "neighboring highway bridge approaches retain the order and geometry of their individual surveys");
        for (auto& entry : scene.cells)
            if (entry.second.tile == map->WaterFillTile()) entry.second.tile = 0;
        Check(map->SurveyLowBridges(true,RandomMapGenerator::LowBridgeApproach::Wood,&scene).empty()
            && map->SurveyLowBridges().size() == bridgeCount
            && map->SurveyLowBridges(true,paved,&scene,nullptr,&departure,2).empty(),
            "the same low bridge survey can read tentative terrain without editing the live moat");
        map->PlaceLowBridges();
        Check(map->placedBridges_.empty(), "infinite detour cannot justify a bridge to the 99-cell island");
        map->GetCellAt(x+5,y+5)->IsoTileTypeIndex = 0;
        map->decorativeTerrain_.assign(map->GetWorkCellCount(), 0);
        map->decorativeTerrain_[x+map->size_.workSide*y] = MapGenConnections::WaterCliffIslandMark;
        map->PlaceLowBridges();
        Check(map->placedBridges_.empty(), "a constructed lake island cannot receive a wooden bridge even at 100 cells");
        map->decorativeTerrain_.clear();
        map->PlaceLowBridges();
        Check(map->placedBridges_.size() == 1, "an unmarked mainland fragment with exactly 100 cells can receive a useful bridge");
        banks = map->MeasureBridgeBanks(map->CaptureTerrainConnections());
        Check(banks.Area({x,y}) == 100, "an existing bridge does not inflate its bank's own area");
    }

    void BridgeTravelBenefit()
    {
        for(bool vertical : {false,true})
        {
            auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,42);LoadTheaterFixture(*map,0);
            const int x=map->size_.mapWidth,y=map->size_.mapHeight;
            const auto point=[&](int a,int b){return CellStruct{static_cast<int16_t>(x+(vertical?b:a)),static_cast<int16_t>(y+(vertical?a:b))};};
            const auto reset=[&](int half) {
                ForCells(*map,[&](MapCell*c,int cx,int cy){
                    const int a=vertical?cy-y:cx-x,b=vertical?cx-x:cy-y;
                    c->IsoTileTypeIndex=std::abs(a)<=1 && b>=-half && b<=half+2?map->waterTileIndex_+8:0;
                    c->Height=0;c->SlopeIndex=0;c->Level=0;c->OverlayTypeIndex=-1;
                    c->AltFlags&=~AltCellFlags_ContainsBuilding;
                });
                map->structures_.clear();
                map->placedBridges_.clear();
            };
            const auto from=point(-4,0);const int dx=vertical?0:1,dy=vertical?1:0;
            reset(16);
            Check(map->BridgeLandDistance(from.X,from.Y,dx,dy,8)==38,"eight-direction lake detour is exactly 38 cells");
            Check(!map->BridgeSavesTravel(from.X,from.Y,dx,dy,8),"saving exactly thirty cells does not justify a bridge");
            reset(17);
            Check(map->BridgeLandDistance(from.X,from.Y,dx,dy,8)==40
                && map->BridgeSavesTravel(from.X,from.Y,dx,dy,8),"saving thirty-two cells justifies a bridge");
            for(int a=-4;a<=4;++a)for(int b=10;b<=12;++b){auto q=point(a,b);map->GetCellAt(q.X,q.Y)->OverlayTypeIndex=vertical?83:74;}
            Check(!map->BridgeSavesTravel(from.X,from.Y,dx,dy,8),"existing bridges reduce the benefit of subsequent bridge candidates");
            reset(1000);
            Check(map->BridgeLandDistance(from.X,from.Y,dx,dy,8)==-1
                && map->BridgeSavesTravel(from.X,from.Y,dx,dy,8),"a bridge may connect previously disconnected land");
            reset(3);map->PlaceLowBridges();int bridges=0;
            ForCells(*map,[&](MapCell*c,int,int){bridges+=c->OverlayTypeIndex>=74 && c->OverlayTypeIndex<=101;});
            Check(bridges==0 && map->structures_.empty(),"a short lake-end detour creates neither bridge nor repair huts");
            reset(1000);map->PlaceLowBridges();bridges=0;
            ForCells(*map,[&](MapCell*c,int,int){bridges+=c->OverlayTypeIndex>=74 && c->OverlayTypeIndex<=101;});
            Check(bridges>0,"bridge placement still connects genuinely separated banks");
            Check(map->structures_.size()>=2,"accepted bridges retain their repair huts");
            for(int density:{0,50,75}) {
                reset(1000);map->placedBridges_.clear();map->config_.connectivity=density;
                map->settings_.MinTiberium=map->settings_.MaxTiberium=0;
                map->PlaceLowBridges();bridges=0;
                ForCells(*map,[&](MapCell*c,int,int){bridges+=c->OverlayTypeIndex>=74 && c->OverlayTypeIndex<=101;});
                if(density==0)Check(bridges==0 && map->structures_.empty(),"zero connectivity cannot be bypassed by the supplemental bridge pass");
                else {
                    Check(bridges>0 && MajorLandComponents(*map)==1,"high connectivity joins separated main banks even with ore disabled");
                    const int spacing=30+(100-density);
                    for(size_t a=0;a<map->placedBridges_.size();++a)for(size_t b=a+1;b<map->placedBridges_.size();++b)
                        Check(std::abs(map->placedBridges_[a].X-map->placedBridges_[b].X)>=spacing
                            || std::abs(map->placedBridges_[a].Y-map->placedBridges_[b].Y)>=spacing,
                            "extra bridges on already-connected banks respect the increased spacing");
                }
            }
            map->config_.connectivity=100;
            reset(1000);
            ForCells(*map,[&](MapCell*c,int cx,int cy){
                const int a=vertical?cy-y:cx-x,b=vertical?cx-x:cy-y;
                c->IsoTileTypeIndex=std::abs(a)<=(b>=8 && b<=14?0:1)?map->waterTileIndex_+8:0;
            });
            map->PlaceLowBridges();
            Check(!map->placedBridges_.empty(),"varying-width river has legal useful bridge candidates");
            if(!map->placedBridges_.empty()) {
                const auto first=map->placedBridges_.front();const int b=vertical?first.X-x:first.Y-y;
                Check(b>=8 && b<=14,"the first bridge chooses the narrow reach ahead of longer valid crossings encountered earlier in scanning");
            }
            reset(1000);
            ForCells(*map,[&](MapCell*c,int cx,int cy){const int a=vertical?cy-y:cx-x;c->IsoTileTypeIndex=std::abs(a)<=17?map->waterTileIndex_+8:0;});
            map->PlaceLowBridges();bridges=0;
            ForCells(*map,[&](MapCell*c,int,int){bridges+=c->OverlayTypeIndex>=74 && c->OverlayTypeIndex<=101;});
            Check(bridges==0 && map->structures_.empty(),"bounded bridge candidates never span an arbitrarily wide water body");
            reset(1000);map->baseLevel_=0;
            const auto groundHeight=[](int a){return (std::max)(0,(std::min)(4,16-a));};
            ForCells(*map,[&](MapCell*c,int cx,int cy){
                const int a=vertical?cy-y:cx-x;
                if(map->IsWaterTile(c)){c->Level=4;return;}
                int z[4];for(int k=0;k<4;++k)z[k]=groundHeight(a+(vertical?MapGenHills::Y[k]:MapGenHills::X[k]));
                c->Level=(std::min)({z[0],z[1],z[2],z[3]});c->SlopeIndex=MapGenHills::Pattern(z);
                c->IsoTileTypeIndex=c->SlopeIndex?map->rampBaseIndex_+c->SlopeIndex-1:0;
            });
            Check(UnreachablePlateauCells(*map)>0,"an elevated bank cut off by water is genuinely unreachable before its bridge");
            map->PlaceLowBridges();
            Check(!map->placedBridges_.empty() && UnreachablePlateauCells(*map)==0,
                "the reachability checker traverses real bridge decks over elevated water and the ordinary slope down to base ground");
            reset(1000);
            ForCells(*map,[&](MapCell*c,int,int){if(!map->IsWaterTile(c))c->Level=4;});
            map->PlaceLowBridges();bridges=0;
            ForCells(*map,[&](MapCell*c,int,int){bridges+=c->OverlayTypeIndex>=74 && c->OverlayTypeIndex<=101;});
            Check(bridges==0 && map->structures_.empty(),"low bridge decks cannot connect banks raised above the water level");
        }
        const auto root=rampDir.parent_path().parent_path().parent_path();
        for(bool editorSettings:{false,true}) {
        const auto fixture=root/"MapGenerator/Tests/Fixtures/BridgeSelection"/(editorSettings?"37684046-v50-c50.state":"37684046-c50.state");
        auto map=std::make_unique<RandomMapGenerator>();
        if(editorSettings){auto settings=map->GetSettings();settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);}
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        auto cfg=Config(mix(37684046u^0xB7E15162u),0,100,60);
        cfg.global=map->RollGlobalOptions(mix(37684046u^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;
        cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.landType=RmLandType::Inland;
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.connectivity=50;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"real bridge selection fixture initializes");LoadRampAttrs(*map);
        if(!std::filesystem::exists(fixture)) {
            std::filesystem::create_directories(fixture.parent_path());
            char previous[64]={};const bool hadPrevious=GetEnvironmentVariableA("RMG_NOBRIDGE",previous,sizeof(previous))>0;
            SetEnvironmentVariableA("RMG_NOBRIDGE","1");
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();
            SetEnvironmentVariableA("RMG_NOBRIDGE",hadPrevious?previous:nullptr);
            WriteConnectionState(*map,fixture);
        }
        Check(ReplayConnectionState(*map,fixture,true,true)==0,"the exact pre-bridge terrain remains a legal immutable input");
        const int before=MajorLandComponents(*map);
        map->PlaceLowBridges();const int after=MajorLandComponents(*map);
        Check(before>1 && after<=(editorSettings?3:1),"bounded bridge plans connect the legal level-matched crossings on both frozen layouts");
        const int spacing=30+(100-cfg.connectivity);
        for(size_t i=0;i<map->placedBridges_.size();++i)for(size_t j=0;j<i;++j)
            Check(std::abs(map->placedBridges_[i].X-map->placedBridges_[j].X)>=spacing
                || std::abs(map->placedBridges_[i].Y-map->placedBridges_[j].Y)>=spacing,
                "necessary real-map bridges retain the configured distance constraint");
        std::printf("BRIDGE-FROZEN editor-settings=%d components=%d/%d bridges=%zu\n",editorSettings?1:0,before,after,map->placedBridges_.size());
        }
    }

    void DecorativeTerrain()
    {
        for(int theater:TestTheaters())
        for (int kind = 0; kind < 3; ++kind)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42u, theater);
            LoadTheaterFixture(*map, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            const int low = map->baseLevel_;
            ForCells(*map, [&](MapCell* c, int, int) {
                c->Level = static_cast<uint8_t>(kind == 2 ? low : low + 4); c->SlopeIndex = 0; c->Height = 0;
                c->IsoTileTypeIndex = kind == 2 ? map->waterTileIndex_ + 8 : 0;
            });
            // This fixture isolates one pit; production earns its pit
            // allowance by having already accepted three small highlands.
            if (kind == 1) map->decorativeHighlands_ = 3;
            const auto rng = map->RNG();
            Check(map->PlaceDecorativeTerrain(x, y, kind, 42u), "micro decoration template is actually placed");
            int cells = 0, land = 0, left=10000, top=10000, right=0, bottom=0;
            struct Core { MapCell* c; int tile, height, level; };
            std::vector<Core> core;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                if (map->decorativeTerrain_.empty() || !map->decorativeTerrain_[cx + map->size_.workSide * cy]) return;
                ++cells;left=(std::min)(left,cx);top=(std::min)(top,cy);right=(std::max)(right,cx);bottom=(std::max)(bottom,cy);
                const auto* attr = map->TileCellAttrAt(c->IsoTileTypeIndex, c->Height);
                Check(attr && attr->hasFrame, "decorative template only uses real TMP subcells");
                if (attr && attr->terrainType == 14) ++land;
                core.push_back({c, c->IsoTileTypeIndex, c->Height, c->Level});
            });
            const int span=kind==2?12:kind==1?18:17;
            Check(cells>0 && cells<=span*span && right-left+1<=span && bottom-top+1<=span, "micro structure stays inside its bounded contour and artwork footprint");
            if (kind == 2) Check(cells >= 12 && land >= 4 && land <= 16, "natural island includes all dry shore cells in its four-to-sixteen-cell area");
            else Check(map->GetCellAt(x, y)->Level == (kind == 1 ? low : low + 8), "micro highland or pit retains its height contrast");
            map->RecalculateCellAttributes();
            for (const auto& s : core)
                Check(s.c->IsoTileTypeIndex == s.tile && s.c->Height == s.height && s.c->Level == s.level,
                      "decoration survives final attribute recalculation");
            R250Random expected = rng, actual = map->RNG();
            Check(expected.Next() == actual.Next(), "decorations consume no terrain RNG");
            const auto before = Fingerprint(*map);
            Check(!map->PlaceDecorativeTerrain(x, y, kind, 43u), "a decoration cannot overlap an existing decoration");
            Check(before == Fingerprint(*map), "rejected decoration leaves terrain unchanged");
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial == 0, "decorative cliff pieces are complete");
        }
    }

    void MicroTerrainRegressions()
    {
        std::set<int> sizes;
        std::set<std::string> outlines;
        int narrowPieces=0, accepted=0;
        for(int theater:TestTheaters())
        for (int variant = 0; variant < 32; ++variant)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42, theater); LoadTheaterFixture(*map, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            const auto initWater = [&](bool single) {
                map->decorativeTerrain_.clear(); map->decorativeIslands_=0;
                ForCells(*map, [&](MapCell* c, int cx, int cy) {
                    c->IsoTileTypeIndex = map->waterTileIndex_ + (single ? 8 : 0);
                    c->Level=0; c->Height=single ? 0 : (cx&1)+2*(cy&1); c->SlopeIndex=0;
                });
            };
            initWater(true);
            const auto rng = map->RNG();
            const auto original=Fingerprint(*map);
            if (!map->PlaceDecorativeTerrain(x,y,2,static_cast<uint32_t>(variant)))
            {
                Check(Fingerprint(*map)==original,"an oversized island variant is rejected atomically");
                continue;
            }
            ++accepted;
            int sand=0, footprint=0, left=10000, top=10000, right=0, bottom=0;
            std::set<std::pair<int,int>> changed;
            ForCells(*map, [&](MapCell* c,int cx,int cy) {
                if(map->decorativeTerrain_.empty() || !map->decorativeTerrain_[cx+map->size_.workSide*cy]) return;
                ++footprint;
                const auto* attr=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                sand+=attr && attr->terrainType==14;
                left=(std::min)(left,cx); top=(std::min)(top,cy);
                right=(std::max)(right,cx); bottom=(std::max)(bottom,cy); changed.emplace(cx,cy);
                Check(map->TileCellHasFrame(c->IsoTileTypeIndex,c->Height), "natural island subtiles exist in both theaters");
                Check(c->IsoTileTypeIndex!=map->clearTileIndex_ && c->IsoTileTypeIndex!=map->sandTileIndex_,
                      "small islands have sandy interiors instead of plain grass");
            });
            Check(sand>=4 && sand<=16, "complete dry island area varies from four to sixteen beach cells");

            sizes.insert(sand);
            std::string outline;
            for (const auto& p : changed) {
                auto* c=map->GetCellAt(p.first,p.second);
                const auto* a=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                if(a && a->terrainType==14) outline+=std::to_string(p.first-left)+","+std::to_string(p.second-top)+";";
            }
            outlines.insert(outline);
            CheckMicroCoast(*map);
            for(const auto& p:changed) {
                auto* c=map->GetCellAt(p.first,p.second);
                const auto* a=map->TileCellAttrAt(c->IsoTileTypeIndex,0);
                narrowPieces+=map->IsShoreTile(c) && a && (a->cellsInX==1 || a->cellsInY==1);
            }
            const auto before=Fingerprint(*map); map->RecalculateCellAttributes();
            Check(Fingerprint(*map)==before, "natural sandy island survives final attribute recalculation");
            R250Random expected=rng, actual=map->RNG();
            Check(expected.Next()==actual.Next(), "natural island growth consumes no terrain RNG");
            for(int reef : {7,8,14})
            {
                initWater(true);
                const int tile=map->waterTileIndex_+reef-1;
                const auto* a=map->TileCellAttrAt(tile,0);
                for(int dy=0;dy<a->cellsInY;++dy) for(int dx=0;dx<a->cellsInX;++dx) {
                    auto* c=map->GetCellAt(x+dx,y+dy);c->IsoTileTypeIndex=tile;c->Height=dx+dy*a->cellsInX;
                }
                const auto prior=Fingerprint(*map);
                Check(!map->PlaceDecorativeTerrain(x,y,2,static_cast<uint32_t>(variant)), "water reefs 7/8/14 are protected from islands");
                Check(Fingerprint(*map)==prior, "rejected reef overlap preserves every water subtile");
            }
            initWater(true);
            bool boundary=false;
            for(const auto& p : changed)
            {
                const int ox=x&~1,oy=y&~1;
                if(changed.count({p.first+1,p.second})
                    || (p.first<=ox+1 && p.first+1>=ox && p.second<=oy+1 && p.second+1>=oy)) continue;
                for(int dy=0;dy<2;++dy) for(int dx=0;dx<2;++dx) {
                    auto* c=map->GetCellAt(p.first+dx,p.second+dy);
                    c->IsoTileTypeIndex=map->waterTileIndex_+1;c->Height=dx+2*dy;
                }
                boundary=true; break;
            }
            const auto prior=Fingerprint(*map);
            const bool placed=map->PlaceDecorativeTerrain(x,y,2,static_cast<uint32_t>(variant));
            Check(boundary,"source-water regression intersects the candidate shore boundary");
            if(placed) {
                CheckMicroCoast(*map);
                ForCells(*map,[&](MapCell*c,int cx,int cy){if(c->IsoTileTypeIndex==map->waterTileIndex_+1)CheckCompleteTerrainImage(*map,cx,cy);});
            } else Check(Fingerprint(*map)==prior,"refusing an incompatible source water image leaves the map unchanged");
            initWater(false);
            if(map->PlaceDecorativeTerrain(x,y,2,static_cast<uint32_t>(variant))) {
                CheckMicroCoast(*map);
                ForCells(*map,[&](MapCell*c,int cx,int cy){if(map->IsWaterTile(c) && std::abs(cx-x)<=15 && std::abs(cy-y)<=15)CheckCompleteTerrainImage(*map,cx,cy);});
            }
            std::printf("natural island theater=%d variant=%d sand=%d footprint=%d\n",theater,variant,sand,footprint);
        }
        Check(accepted>=20*static_cast<int>(TestTheaters().size()) && outlines.size()>=10 && narrowPieces>0,
              "islands provide many distinct natural outlines with real narrow shore strips");
        Check(sizes.size()>=6 && *sizes.begin()==4 && *sizes.rbegin()==16,
              "natural islands include intermediate land areas instead of only multiples of four");
        for (int dir = 0; dir < 4; ++dir)
        {
            auto map = std::make_unique<RandomMapGenerator>(); Prepare(*map);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            const int nx[4] = {1,0,-1,0}, ny[4] = {0,1,0,-1};
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                const int d = (cx-x)*nx[dir] + (cy-y)*ny[dir];
                c->Level = d <= 0 ? 8 : d <= 2 ? 4 : 0;
                c->IsoTileTypeIndex = 0; c->Height = 0; c->SlopeIndex = 0;
            });
            map->PlaceCliffs(); map->CorrectCliffTiles(); map->RepairCliffPieces();
            for (int t = -10; t <= 10; ++t)
            {
                int upper = 0, lower = 0;
                for (int d = -1; d <= 4; ++d)
                {
                    const auto* c = map->GetCellAt(x + d*nx[dir] - t*ny[dir], y + d*ny[dir] + t*nx[dir]);
                    if (map->CliffSubCellZ(c->IsoTileTypeIndex - map->shoreTileIndex_ + 1, c->Height) != 4) continue;
                    upper += c->Level == 8; lower += c->Level == 4;
                }
                Check(upper > 0 && lower > 0, "two-cell terraces retain both complete cliff levels in every direction");
            }
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial == 0, "adjacent terrace cliff pieces retain their own walls and correct feet");
        }
        {
            auto map = std::make_unique<RandomMapGenerator>(); Prepare(*map);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            auto* foreign = map->GetCellAt(x + 1, y);
            foreign->IsoTileTypeIndex = map->shoreTileIndex_ + 25; foreign->Level = 8;
            const auto before = Fingerprint(*map);
            map->currentBuildingType_ = map->shoreTileIndex_ + 22;
            map->SetFoundationCenter({static_cast<int16_t>(x), static_cast<int16_t>(y)});
            bool placed = true;
            Check(!map->PlaceIsoTile(0, 0, 4, -1, &placed, 0) && !placed,
                  "long horizontal wall cannot share a same-height foreign wall");
            Check(Fingerprint(*map) == before, "conflicting horizontal cliff placement is atomic");
            auto* wall = map->GetCellAt(x, y);
            wall->IsoTileTypeIndex = map->shoreTileIndex_ + 22; wall->Height = 0; wall->Level = 8;
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial > 0, "audit detects an overlapping wall even when every footprint cell is a cliff");
        }
    }

    void RiverbankShapePlanning()
    {
        for(const uint32_t seed:{7u,42u,2026u}) {
            const MapGenLandformOutline::RiverBanks profile(seed);
            const auto inlet=profile.At(11,0);
            Check(inlet.cells==11 && inlet.left==5,"river banks start at the surveyed inlet");
            int widths=0,asymmetry=0;
            for(int step=10;step<160;++step) {
                const auto bank=profile.At(11,step);
                const double right=bank.cells-1-bank.left;
                Check(bank.left>=1. && right>=1.,"both banks leave the river course inside the section");
                widths+=bank.cells!=11;
                asymmetry+=std::abs(bank.left-right)>1.;
                const auto narrow=profile.At(2,step);
                Check(narrow.cells==2 && narrow.left==.5,"a narrow stream keeps its open section");
            }
            Check(widths && asymmetry,"wide channels support both width variation and independent banks");
        }
        for (uint32_t seed : {7u, 42u, 2026u})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, seed);
            const int cx = map->size_.mapWidth, cy = map->size_.mapHeight;
            map->baseLevel_ = 0;
            ForCells(*map, [&](MapCell* c, int, int y) {
                const int d = std::abs(y - cy);
                c->IsoTileTypeIndex = d >= 33 ? map->waterTileIndex_
                    : d >= 31 ? map->shorePieces_ : 0;
                c->Level = d < 26 ? 4 : 0;
                c->SlopeIndex = 0; c->Height = 0;
            });
            const R250Random rng = map->RNG();
            const int changed = map->VaryRiverbankCliffs();
            Check(changed > 0, "the river-bank height field varies independently of ramp placement");
            int retained = 0, inset = 0;
            ForCells(*map, [&](MapCell* c, int, int y) {
                const int d = std::abs(y - cy);
                if (d < 26) { retained += c->Level == 4; inset += c->Level == 0; }
                if (d >= 31)
                    Check(c->Level == 0 && c->IsoTileTypeIndex == (d >= 33 ? map->waterTileIndex_ : map->shorePieces_),
                          "bank shaping preserves all lake and river artwork");
            });
            Check(inset > 0 && retained > inset * 2, "local cliff setbacks preserve most highland rather than deleting the strip");
            int nearest = 1000, farthest = 0;
            for (int x = cx - 35; x <= cx + 35; ++x)
            for (int y = cy - 29; y <= cy + 29; ++y)
            {
                const auto* c = map->GetCellAt(x, y);
                if (!c || c->Level != 4) continue;
                for (int dy : {-1, 1})
                {
                    const auto* n = map->GetCellAt(x, y + dy);
                    if (n && n->Level == 0)
                    {
                        const int distance = 31 - std::abs(y - cy);
                        nearest = (std::min)(nearest, distance);
                        farthest = (std::max)(farthest, distance);
                    }
                }
            }
            Check(farthest >= nearest + 4, "cliff-to-bank spacing includes close and distant sections on the same strip");
            R250Random expected = rng, actual = map->RNG();
            Check(expected.Next() == actual.Next(), "bank shape planning does not consume terrain RNG");
            map->InitRegions(); map->ReseedRegions();
            map->PlaceRiverbankRamps();
            Check(!map->placedRamps_.empty(), "river-bank slopes find a crossing on the settled rim");
            map->FixCliffLevels(); map->EnsurePlateauReachability();
            map->PlaceCliffs(); map->CorrectCliffTiles(); map->RepairCliffPieces();
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial == 0, "inset bank sections retain complete cliff artwork");
        }
    }

    void ReportedCliffSeeds()
    {
        struct Fixture { uint32_t global, map; int water, x, y, size = 100; };
        for (const Fixture f : {Fixture{794160468u, 748800788u, 20, 96, 91},
                                Fixture{794160468u, 748800788u, 60, 94, 94},
                                Fixture{826467046u, 1609012998u, 60, 114, 70},
                                Fixture{831099203u, 3576371795u, 60, 117, 71, 80},
                                Fixture{831346640u, 1324025552u, 60, 100, 80, 80},
                                Fixture{836124812u, 4290301132u, 60, 67, 100, 80}})
        {
            const char* selectedGlobal=std::getenv("RMG_REPORTED_GLOBAL");
            if(selectedGlobal && std::strtoul(selectedGlobal,nullptr,10)!=f.global)continue;
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(f.map, 0, 100, f.water);
            auto settings = map->GetSettings();
            settings.VegetationMinimums.assign(5, 50);
            settings.VegetationMaximums.assign(5, 50);
            map->SetSettings(settings);
            cfg.global = map->RollGlobalOptions(f.global);
            cfg.randomSeed = static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity = 100;
            cfg.global.waterAmount = cfg.waterAmount = f.water;
            cfg.overrideMapWidth = cfg.overrideMapHeight = f.size;
            cfg.landType = RmLandType::Inland;
            LoadTheaterFixture(*map, 0);
            Check(map->GenerateMapBody(cfg), "reported cliff seed initializes");
            LoadRampAttrs(*map);
            std::printf("reported global=%u map=%u water=%d reported=(%d,%d) transposed=(%d,%d)\n",
                        f.global, f.map, f.water, f.x, f.y, f.y, f.x);
            const auto trace = [&](const char* stage) {
                int raised = 0, upper = 0, walls = 0, ramps = 0, corners = 0;
                ForCells(*map, [&](MapCell* c, int x, int y) {
                    raised += c->Level >= map->baseLevel_ + 4;
                    upper += c->Level >= map->baseLevel_ + 8;
                    walls += c->IsoTileTypeIndex >= map->shoreTileIndex_
                        && c->IsoTileTypeIndex < map->shoreTileIndex_ + 40;
                    ramps += map->IsRampArtCell(c);
                    const auto* n = map->GetCellAt(x, y - 1);
                    const auto* w = map->GetCellAt(x - 1, y);
                    if (n && w && n->Level == c->Level + 4 && w->Level == c->Level + 4)
                        ++corners;
                });
                std::printf("reported %s raised=%d upper=%d cliff=%d ramp=%d corners=%d\n",
                            stage, raised, upper, walls, ramps, corners);
                for (int y = f.y - 3; y <= f.y + 3; ++y)
                {
                    for (int x = f.x - 3; x <= f.x + 3; ++x)
                    {
                        const auto* c = map->GetCellAt(x, y);
                        if (c) std::printf(" (%d,%d)=%d/C%d/h%d/s%d", x, y, c->Level,
                            c->IsoTileTypeIndex - map->shoreTileIndex_ + 1, c->Height, c->SlopeIndex);
                    }
                    std::printf("\n");
                }
            };
            map->GenerateSpecialTerrain(); map->PrepareWaterShores();
            map->InitRegions();
            map->RebuildRegionBodies(); map->NormalizeTerrainDatum(); map->TrimUnwallableCliffRim();
            map->BuildCliffPlateaus(); trace("plateaus");
            map->SmoothCliffShape(); map->TrimUnwallableCliffRim(); map->EnforceMaxLevelStep();
            int upperBefore=0;ForCells(*map,[&](MapCell*c,int,int){upperBefore+=c->Level>=8;});
            const int reportedMiddleA=map->GetCellAt(117,71)->Level,reportedMiddleB=map->GetCellAt(118,70)->Level;
            map->ReseedRegions(); trace("reseed");
            if (f.global == 831099203u)
            {
                // River planning changes the geography at these coordinates.
                // HistoricalOverlapInput retains the original placed-terrace
                // assertions; this live input must preserve its actual plane.
                Check(map->GetCellAt(117, 71)->Level == reportedMiddleA && map->GetCellAt(118, 70)->Level == reportedMiddleB,
                      "ramp builders preserve the actual input planes at the old overlap coordinates");
                int upperAfter=0;ForCells(*map,[&](MapCell*c,int,int){upperAfter+=c->Level>=8;});
                Check(upperAfter*5>=upperBefore*4,
                      "ramp planning preserves the actual upper plateau after the upstream contour changes");
            }
            map->ConnectRegions(); trace("connect");
            map->FixCliffLevels(); trace("fix");
            std::printf("reported riverbank=%d\n", map->PlaceRiverbankRamps());
            map->EnsurePlateauReachability(); trace("height");
            const auto rampInput=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Tests/Fixtures/ReportedCliffs/794160468-ramp-field.bin";
            if(f.global==794160468u && f.water==60 && !std::filesystem::exists(rampInput)) {
                std::ofstream out(rampInput,std::ios::binary);
                const auto write=[&](const auto& value){out.write(reinterpret_cast<const char*>(&value),sizeof(value));};
                const auto vector=[&](const auto& values){const uint32_t count=static_cast<uint32_t>(values.size());write(count);if(count)out.write(reinterpret_cast<const char*>(values.data()),count*sizeof(values[0]));};
                const uint32_t magic=0x52524331;write(magic);write(map->size_.workSide);write(map->baseLevel_);write(map->genCode_);write(map->rng_);
                std::vector<RandomMapGenerator::RampCellBackup> cells;
                ForCells(*map,[&](MapCell*c,int x,int y){cells.push_back({*c,map->WorkAt(x,y)});});
                vector(cells);vector(map->decorativeTerrain_);vector(map->waterfallApron_);vector(map->placedRamps_);
                const uint32_t count=static_cast<uint32_t>(map->rampTransactions_.size());write(count);
                for(const auto& transaction:map->rampTransactions_){write(transaction.x);write(transaction.y);write(transaction.level);vector(transaction.before);}
                Check(static_cast<bool>(out),"the exact pre-cliff field and every committed ramp transaction are frozen");
            }
            map->PlaceCliffs(); trace("placed");
            map->CorrectCliffTiles(); map->RepairCliffPieces(); trace("repaired");
            map->ResolveTerrainSeams(); map->FillGreenPlaceholders();
            // Complete the same region-finalization sequence as MakeRegions;
            // the old stage-by-stage probe stopped before shore/fall joins.
            map->FinalizeRegionConnections();
            map->PlaceWaterCliffs();
            map->PlaceHighWoodBridges(true);
            map->PlaceLowBridges();
            if (f.global == 831346640u) {
                // The coastal stage supersedes the early inset-bank planner.
                // Require actual river-facing water cliffs and a native ramp
                // on their connected cliff contour, rather than its old quota.
                using namespace MapGenConnections;
                const auto scene=map->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);
                using Key=std::tuple<int,int,int,int,int>;
                std::map<Key,int> ports;std::vector<int> parent(audit.pieces.size());
                for(size_t i=0;i<parent.size();++i)parent[i]=static_cast<int>(i);
                const auto root=[&](int id){while(parent[id]!=id)id=parent[id];return id;};
                for(size_t i=0;i<audit.pieces.size();++i) {
                    const auto& p=audit.pieces[i];if(!p.complete)continue;
                    for(const auto& e:scene.shapes.at(p.tile).ports)if(e.domain==Domain::Cliff)
                        ports[{p.x+e.x,p.y+e.y,e.dir,e.side,p.datum+e.datum}]=static_cast<int>(i);
                }
                constexpr int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
                for(const auto& entry:ports) {
                    const auto [x,y,d,side,z]=entry.first;
                    const auto mate=ports.find({x+dx[d],y+dy[d],d^2,side,z});
                    if(mate!=ports.end())parent[root(entry.second)]=root(mate->second);
                }
                std::set<int> riverContours;std::map<int,int> nativeRamps;int wet=0;
                for(size_t i=0;i<audit.pieces.size();++i) {
                    const auto& p=audit.pieces[i];const auto& art=scene.shapes.at(p.tile);if(!p.complete)continue;
                    if(art.kind==Kind::Ramp)++nativeRamps[root(static_cast<int>(i))];
                    if(art.kind!=Kind::WaterCliff)continue;
                    bool river=false;
                    for(const auto& frame:art.frames)for(int yy=-3;yy<=3 && !river;++yy)for(int xx=-3;xx<=3;++xx) {
                        const int x=p.x+frame.x+xx,y=p.y+frame.y+yy;
                        if(x<0 || y<0 || x>=map->size_.workSide || y>=map->size_.workSide)continue;
                        const size_t at=x+map->size_.workSide*y;
                        if(at<map->riverChannelMask_.size() && map->riverChannelMask_[at]){river=true;break;}
                    }
                    if(river){++wet;riverContours.insert(root(static_cast<int>(i)));}
                }
                int ramps=0;for(int id:riverContours)ramps+=nativeRamps[id];
                std::printf("REPORTED-NATIVE-BANK wet-images=%d connected-ramps=%d hard=%d\n",wet,ramps,audit.HardErrors());
                Check(audit.HardErrors()==0 && wet>0 && ramps>0,
                      "the complete reported lake-river layout has real native bank cliffs and a joined ramp");
            }
            if(f.global==794160468u && f.water==60) {
                std::printf("REPORTED-REGIONS hard=%d ramps=%zu\n",map->AuditTerrainConnections().HardErrors(),map->placedRamps_.size());
                for(const auto& ramp:map->placedRamps_)if(ramp.x>=42 && ramp.x<=80 && ramp.y>=45 && ramp.y<=90)
                    std::printf("REPORTED-RAMP x=%d y=%d region=%d level=%d\n",ramp.x,ramp.y,ramp.region,ramp.level);
            }
            if(std::getenv("RMG_DEBUG_HILL_STAGES")) {
                const auto auditStage=[&](const char*stage){const auto a=map->AuditTerrainConnections();std::printf("REPORTED-HILL-STAGE %s hard=%d naked=%d\n",stage,a.HardErrors(),a.Count("unpainted_height_edge"));};
                auditStage("regions");map->RefineConnectedTiles(false);auditStage("refine");map->AddDecorativeTerrain();auditStage("decorations");map->CreateDirtRoads();auditStage("roads");map->GenerateOrganicHills();auditStage("hills");
            } else map->PlanLandStructure();trace("hills");
            map->FinalTerrainAudit();
            CheckHeightRange(*map);
            Check(map->terrainAudit_.cliffPartial == 0, "reported seed retains complete cliff footprints");
            const auto completeAudit=map->AuditTerrainConnections();
            if(completeAudit.HardErrors()) {
                const auto output=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Release/ReliefRiverQA";
                const auto fixtures=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Tests/Fixtures/ReportedCliffs";
                std::filesystem::create_directories(fixtures);
                const auto name=std::to_string(f.global)+"-"+std::to_string(f.map);
                if(!std::filesystem::exists(fixtures/(name+".state")))WriteConnectionState(*map,fixtures/(name+".state"));
                std::ofstream(output/(name+"-reported.json"))<<completeAudit.Json();
                const auto wide=std::filesystem::path("MapGenerator/Tests/Fixtures/WideContours");std::filesystem::create_directories(wide);
                if(!std::filesystem::exists(wide/(name+".state")))WriteConnectionState(*map,wide/(name+".state"));
                for(const auto& issue:completeAudit.issues)if(issue.hard)
                    std::printf("REPORTED-ISSUE global=%u code=%s x=%d y=%d tile=%d\n",f.global,issue.code.c_str(),issue.x,issue.y,issue.tile);
            }
            Check(completeAudit.HardErrors()==0,"each regenerated reported cliff seed passes every complete-map terrain constraint");
            if(f.global==794160468u && f.water==60) {
                const auto input=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Tests/Fixtures/ReportedCliffs/794160468-748800788.state";
                Check(ReplayConnectionState(*map,input,true,true)==2,"the immutable original dependent cliff joins remain checker counterexamples");
                std::map<std::pair<int,int>,std::tuple<int,int,int>> originalCoast;
                for(bool recover:{false,true}) {
                    auto replay=std::make_unique<RandomMapGenerator>();replay->SetSettings(settings);LoadTheaterFixture(*replay,0);
                    Check(replay->GenerateMapBody(cfg),"the frozen ramp transaction replay initializes");LoadRampAttrs(*replay);
                    std::ifstream in(rampInput,std::ios::binary);
                    const auto read=[&](auto& value){in.read(reinterpret_cast<char*>(&value),sizeof(value));};
                    const auto vector=[&](auto& values){uint32_t count=0;read(count);values.resize(count);if(count)in.read(reinterpret_cast<char*>(values.data()),count*sizeof(values[0]));};
                    uint32_t magic=0,count=0;int side=0;read(magic);read(side);read(replay->baseLevel_);read(replay->genCode_);read(replay->rng_);
                    Check(magic==0x52524331 && side==replay->size_.workSide,"the immutable ramp input retains its exact layout version and dimensions");
                    std::vector<RandomMapGenerator::RampCellBackup> cells;vector(cells);
                    for(const auto& old:cells){const int x=old.cell.MapCoords&0xffff,y=static_cast<uint32_t>(old.cell.MapCoords)>>16;*replay->GetCellAt(x,y)=old.cell;replay->WorkAt(x,y)=old.work;}
                    vector(replay->decorativeTerrain_);vector(replay->waterfallApron_);vector(replay->placedRamps_);read(count);replay->rampTransactions_.resize(count);
                    for(auto& transaction:replay->rampTransactions_){read(transaction.x);read(transaction.y);read(transaction.level);vector(transaction.before);}
                    Check(static_cast<bool>(in),"the frozen ramp heights, work data and rollback records load completely");
                    const auto ramps=replay->placedRamps_.size();
                    replay->PlaceCliffs();replay->CorrectCliffTiles();replay->RepairCliffPieces();replay->ResolveTerrainSeams();replay->FillGreenPlaceholders();
                    replay->FinalizeRegionConnections(recover);
                    const auto audit=replay->AuditTerrainConnections();
                    Check(audit.HardErrors()==0 && IncompleteStructuralImages(*replay)==0,
                          "the identical frozen ramp field repairs every join through complete native images");
                    if(!recover)Check(replay->placedRamps_.size()==ramps,
                          "disabled rollback preserves every recorded ramp while ordinary connection repair succeeds");
                    else Check(replay->placedRamps_.size()<=ramps && replay->placedRamps_.size()+1>=ramps,
                          "optional recovery never discards valid neighbouring ramps or requires needless rollback");
                    ForCells(*replay,[&](MapCell*c,int x,int y){if(!recover && (replay->IsWaterTile(c) || replay->IsShoreTile(c)))originalCoast[{x,y}]={c->IsoTileTypeIndex,c->Height,c->Level};});
                    if(recover)for(const auto& old:originalCoast){const auto*c=replay->GetCellAt(old.first.first,old.first.second);Check(std::make_tuple(c->IsoTileTypeIndex,int(c->Height),int(c->Level))==old.second,"ramp rollback preserves every frozen water and shoreline cell");}
                    const auto directory=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Release/LowReliefLegacyWaterQA";
                    std::ofstream dump(directory/(recover?"Frozen-ramp-after.txt":"Frozen-ramp-before.txt"));ForCells(*replay,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
                    std::printf("FROZEN-RAMP recovery=%d hard=%d ramps=%zu/%zu\n",recover?1:0,audit.HardErrors(),ramps,replay->placedRamps_.size());
                }
            }
            if(f.global==831099203u) {
                const auto fixtures=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Tests/Fixtures/ReportedCliffs";
                for(const char* name:{"831099203-3576371795.state","831099203-3576371795-pre-hills.state"})
                    Check(ReplayConnectionState(*map,fixtures/name,true,true)==2,"both immutable original layouts still expose the two invalid ramp-side cliff ports");
            }
        }
    }

    void HistoricalOverlapInput()
    {
        // The quota-lake fix changes this seed's earlier water stage. Replay
        // its recorded pre-stamp field so the original coordinates keep their
        // two-level assertions even when later generation changes geography.
        const auto path = rampDir.parent_path().parent_path().parent_path()
            / "MapGenerator" / "Tests" / "Fixtures" / "838418484-cliff-input.txt";
        std::ifstream input(path);
        int width=0, height=0, base=0;
        Check(static_cast<bool>(input >> width >> height >> base), "historical cliff input fixture is available");
        if (!input || width != 80 || height != 80) return;
        auto map=std::make_unique<RandomMapGenerator>();
        auto cfg=Config(838418484u,0,100,60);
        cfg.overrideMapWidth=width; cfg.overrideMapHeight=height;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg), "historical overlapping cliff fixture initializes");
        LoadRampAttrs(*map); map->baseLevel_=base;
        ForCells(*map,[&](MapCell* c,int x,int y) {
            c->IsoTileTypeIndex=0;c->Height=0;c->Level=0;c->SlopeIndex=0;
            map->WorkAt(x,y).Byte(74)=1;
        });
        int recordX,recordY,tile,sub,level,slope,enabled,records=0;
        while(input >> recordX >> recordY >> tile >> sub >> level >> slope >> enabled)
        {
            auto* c=map->GetCellAt(recordX,recordY);
            Check(c!=nullptr, "historical cliff record has legal coordinates");
            if(!c) continue;
            c->IsoTileTypeIndex=tile;c->Height=static_cast<uint8_t>(sub);
            c->Level=static_cast<uint8_t>(level);c->SlopeIndex=static_cast<uint8_t>(slope);
            map->WorkAt(recordX,recordY).Byte(74)=static_cast<uint8_t>(enabled); ++records;
        }
        Check(input.eof() && records==6194, "historical input preserves the complete sparse height/art field");
        map->CaptureCliffGround();
        ForCells(*map,[&](MapCell* c,int,int) {
            if(c->SlopeIndex==0 && map->IsPlaceholderTile(c)) map->PlaceCliffPiece(c,-1);
        });
        map->cliffGroundLevels_.clear();
        map->CorrectCliffTiles();map->RepairCliffPieces();map->ResolveTerrainSeams();map->RemoveCliffsOverRamps();
        Check(map->GetCellAt(108, 56)->Level == 8, "overlap repair retains the upper plateau");
        for (int x = 105; x <= 111; ++x)
        {
            const auto* upper = map->GetCellAt(x, 57);
            const auto* lower = map->GetCellAt(x, 59);
            Check(map->CliffSubCellZ(upper->IsoTileTypeIndex - map->shoreTileIndex_ + 1, upper->Height) == 4
                && upper->Level == 8, "upper terrace keeps its wall across the overlap run");
            Check(map->CliffSubCellZ(lower->IsoTileTypeIndex - map->shoreTileIndex_ + 1, lower->Height) == 4
                && lower->Level == 4, "lower terrace wall is present below the upper cliff feet");
        }
        const auto* corner=map->GetCellAt(118,54);
        Check(corner->Level==4 && map->CliffSubCellZ(corner->IsoTileTypeIndex-map->shoreTileIndex_+1,corner->Height)==4
            && map->GetCellAt(119,54)->Level==0 && map->GetCellAt(115,54)->Level==8,
            "corner overlap retains the upper wall, lower wall and low-side foot");

        map->FinalTerrainAudit();
        Check(map->terrainAudit_.cliffPartial==0,"historical double-cliff input retains exact complete footprints");
        CheckHeightRange(*map);
    }

    void HistoricalLongCliffInput()
    {
        // Preserve the original staircase near (73,89), before contour repair.
        const auto path=rampDir.parent_path().parent_path().parent_path()
            / "MapGenerator" / "Tests" / "Fixtures" / "838492765-cliff-input.txt";
        std::ifstream input(path);
        int width=0,height=0,base=0;
        Check(static_cast<bool>(input>>width>>height>>base), "historical long-cliff input is available");
        if (!input || width!=80 || height!=80) return;
        auto map=std::make_unique<RandomMapGenerator>();
        auto cfg=Config(838492765u,0,100,60);
        cfg.overrideMapWidth=width;cfg.overrideMapHeight=height;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg), "historical long-cliff input initializes");
        LoadRampAttrs(*map);map->baseLevel_=base;
        ForCells(*map,[&](MapCell* c,int x,int y) {
            c->IsoTileTypeIndex=0;c->Height=0;c->Level=0;c->SlopeIndex=0;
            map->WorkAt(x,y).Byte(74)=1;
        });
        int x,y,tile,sub,level,slope,enabled,records=0;
        while(input>>x>>y>>tile>>sub>>level>>slope>>enabled)
        {
            auto* c=map->GetCellAt(x,y);
            Check(c!=nullptr,"historical long-cliff coordinates are legal");
            if (!c) continue;
            c->IsoTileTypeIndex=tile;c->Height=static_cast<uint8_t>(sub);
            c->Level=static_cast<uint8_t>(level);c->SlopeIndex=static_cast<uint8_t>(slope);
            map->WorkAt(x,y).Byte(74)=static_cast<uint8_t>(enabled);++records;
        }
        Check(input.eof() && records==5065,"historical long-cliff sparse input is complete");
        std::vector<MapCell*> oldCorners;
        for(int cy=79;cy<=99;++cy) for(int cx=63;cx<=83;++cx)
        {
            auto* c=map->GetCellAt(cx,cy);
            if(c && map->IsPlaceholderTile(c) && (map->CliffMask(c)&0xA0)==0xA0) oldCorners.push_back(c);
        }
        Check(oldCorners.size()==6,"original horizontal run retains all six competing corners");
        std::vector<CellStruct> cornerCoords;int available=0;
        for(const auto* c:oldCorners) {
            const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;
            cornerCoords.push_back({static_cast<int16_t>(x),static_cast<int16_t>(y)});
            available+=map->CoastalCliffLevelLimit(x,y)>=c->Level+4;
        }
        // Preserve the exact original coast; use a separate dry-material
        // counterfactual to prove notch filling has not become a no-op.
        auto dry=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*dry,0);
        Check(dry->GenerateMapBody(cfg),"the independent dry notch-control copy initializes");LoadRampAttrs(*dry);dry->baseLevel_=base;
        ForCells(*map,[&](MapCell* c,int x,int y) {
            auto* target=dry->GetCellAt(x,y);*target=*c;dry->WorkAt(x,y)=map->WorkAt(x,y);
            if(dry->IsWaterTile(target) || dry->IsShoreTile(target)){target->IsoTileTypeIndex=dry->greenTileIndex_;target->Height=0;}
        });
        dry->RepairCliffHeightfield();int dryFilled=0;
        for(const auto xy:cornerCoords)dryFilled+=dry->GetCellAt(xy.X,xy.Y)->Level==4;
        Check(dryFilled>0 && dryFilled<static_cast<int>(oldCorners.size()),
              "unprotected competing notches still fill alternately without erasing the original cliff run");
        map->RepairCliffHeightfield();
        int filled=0;
        for(const auto* c:oldCorners) { Check(c->Level==0 || c->Level==4,"notch repair changes at most one cliff level");filled+=c->Level==4; }
        Check(filled<static_cast<int>(oldCorners.size()) && (available?filled>0:filled==0),
              "notch filling respects the original coastal height cap while preserving the cliff run");
        map->CaptureCliffGround();
        std::vector<MapCell*> survivingCorners;
        for(int cy=79;cy<=99;++cy) for(int cx=63;cx<=83;++cx)
        {
            auto* c=map->GetCellAt(cx,cy);
            if(c && map->IsPlaceholderTile(c) && (map->CliffMask(c)&0xA0)==0xA0) survivingCorners.push_back(c);
        }
        Check(survivingCorners.size()>=2,"repaired horizontal run retains several visible turns");
        ForCells(*map,[&](MapCell* c,int,int) {
            if(c->SlopeIndex==0 && map->IsPlaceholderTile(c)) map->PlaceCliffPiece(c,-1);
        });
        map->cliffGroundLevels_.clear();
        map->CorrectCliffTiles();map->RepairCliffPieces();map->ResolveTerrainSeams();map->RemoveCliffsOverRamps();
        for(const auto* c:survivingCorners)
            Check(map->IsCliffFamilyTile(c) && c->Level==4,
                  "every surviving horizontal turn retains its visible four-level cliff wall");
        map->FinalTerrainAudit();
        Check(map->terrainAudit_.cliffPartial==0,"historical horizontal facade has no foreign or overlapping subtiles");
        CheckHeightRange(*map);
    }

    void HistoricalStraightRampSeam()
    {
        const auto path=rampDir.parent_path().parent_path().parent_path()
            / "MapGenerator" / "Tests" / "Fixtures" / "838294875-ramp-seam.txt";
        for(int datum:{0,4}) {
            std::ifstream input(path);int width=0,height=0,base=0;
            Check(static_cast<bool>(input>>width>>height>>base),"historical straight ramp seam is available");
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(838294875u);
            cfg.overrideMapWidth=width;cfg.overrideMapHeight=height;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"historical seam initializes");LoadRampAttrs(*map);
            ForCells(*map,[&](MapCell*c,int x,int y){c->Level=datum;c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;map->WorkAt(x,y).Byte(74)=1;});
            int x,y,t,h,l,slope,e;
            while(input>>x>>y>>t>>h>>l>>slope>>e) {
                auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=static_cast<uint8_t>(h);
                c->Level=l+datum;c->SlopeIndex=static_cast<uint8_t>(slope);
            }
            // Keep the original completed seam through subsequent correction
            // and cleanup, independently of changes in the earlier shape stage.
            map->CorrectCliffTiles();map->RepairRampCliffCorners();
            map->RemoveCliffsOverRamps();map->RecalculateCellAttributes();map->Cleanup();map->Done();
            const auto*wall=map->GetCellAt(85,93),*foot=map->GetCellAt(86,93);
            Check(wall->IsoTileTypeIndex==map->shoreTileIndex_+17 && wall->Height==0
                && foot->IsoTileTypeIndex==wall->IsoTileTypeIndex && foot->Height==1
                && wall->Level==datum+4 && foot->Level==datum,
                "reported straight ramp seam keeps its full directional pair");
        }
    }

    void RecentCliffSeeds()
    {
        int pits=0, islands=0;
        std::set<std::string> actualIslandOutlines;
        for (uint32_t seed : {838294875u, 838361234u, 838418484u, 838492765u})
        {
            const auto mix = [](uint32_t v) {
                v ^= v >> 16; v *= 0x85EBCA6Bu; v ^= v >> 13;
                v *= 0xC2B2AE35u; return v ^ (v >> 16);
            };
            auto map = std::make_unique<RandomMapGenerator>();
            auto settings = map->GetSettings();
            settings.VegetationMinimums.assign(5, 50);
            settings.VegetationMaximums.assign(5, 50);
            map->SetSettings(settings);
            auto cfg = Config(mix(seed ^ 0xB7E15162u), 0, 100, 60);
            cfg.global = map->RollGlobalOptions(mix(seed ^ 0x243F6A88u));
            cfg.randomSeed = static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity = 100;
            cfg.global.waterAmount = cfg.waterAmount = 60;
            cfg.overrideMapWidth = cfg.overrideMapHeight = 80;
            cfg.landType = RmLandType::Inland;
            LoadTheaterFixture(*map, 0);
            Check(map->GenerateMapBody(cfg), "recent single-seed fixture initializes");
            LoadRampAttrs(*map);
            map->GenerateSpecialTerrain(); map->PrepareWaterShores(); map->InitRegions();
            map->MakeRegions(); map->RecalculateCellAttributes();
            map->CreateStartingPoints(); map->AddTechBuildings(); map->AddTiberium();map->FinishRegionPlanning();
            map->RecalculateCellAttributes(); map->RecalculateCellAttributes();
            map->PlanLandStructure(); ReplayLegacySurface(*map); map->RecalculateCellAttributes();
            map->PruneTerrainTrees(); map->Cleanup(); map->Done();
            map->FinalTerrainAudit();
            CheckHeightRange(*map);
            Check(map->terrainAudit_.cliffPartial == 0, "recent seed retains exact wall ownership, footprint roles and levels");
            Check(map->decorativeHighlands_ > 0, "real final pipeline places micro highlands");
            std::set<std::pair<int,int>> dry;
            ForCells(*map,[&](MapCell*c,int x,int y){
                if(!map->decorativeTerrain_.empty() && (map->decorativeTerrain_[x+map->size_.workSide*y]&3)==3) {
                    const auto*a=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                    if(a && a->terrainType==14)dry.emplace(x,y);
                }
            });
            int largest=0;
            while(!dry.empty()) {
                std::vector<std::pair<int,int>> group{*dry.begin()};dry.erase(dry.begin());
                for(size_t i=0;i<group.size();++i)for(const auto d:{std::pair<int,int>{1,0},{-1,0},{0,1},{0,-1}}) {
                    const auto q=std::make_pair(group[i].first+d.first,group[i].second+d.second);
                    if(dry.erase(q))group.push_back(q);
                }
                int left=10000,top=10000;
                for(const auto p:group){left=(std::min)(left,p.first);top=(std::min)(top,p.second);}
                std::sort(group.begin(),group.end());std::string outline;
                for(const auto p:group)outline+=std::to_string(p.first-left)+","+std::to_string(p.second-top)+";";
                actualIslandOutlines.insert(outline);largest=(std::max)(largest,static_cast<int>(group.size()));
                std::printf("actual island seed=%u land=%zu\n",seed,group.size());
            }
            if(map->decorativeIslands_)Check(largest>=8,"maps that can fit islands place a medium one before filling the quota with tiny variants");
            pits+=map->decorativePits_; islands+=map->decorativeIslands_;
            std::printf("recent UI seed=%u decorations high=%d pit=%d island=%d\n", seed,
                map->decorativeHighlands_, map->decorativePits_, map->decorativeIslands_);
            // Optional cell dump for inspecting both the generator and the
            // transposed editor coordinates without changing normal test output.
            wchar_t dumpDir[MAX_PATH] = {};
            if (GetEnvironmentVariableW(L"RMG_TEST_DUMP", dumpDir, MAX_PATH))
            {
                std::ofstream dump(std::filesystem::path(dumpDir) / (std::to_string(seed) + ".txt"));
                ForCells(*map, [&](MapCell* c, int x, int y) {
                    dump << x << ' ' << y << ' ' << c->IsoTileTypeIndex << ' ' << static_cast<int>(c->Height)
                         << ' ' << static_cast<int>(c->Level) << ' ' << static_cast<int>(c->SlopeIndex) << '\n';
                });
            }
        }
        Check(pits>0 && islands>0, "full feedback seed set actually places micro pits and natural islands");
        Check(actualIslandOutlines.size()>=3,"complete feedback maps contain several different island outlines");
    }

    // Count sliding twelve-edge arcs dominated by short alternating turns.
    // This measures the frozen input's geometry before any wall art is placed.
    int ShortTurnWindows(RandomMapGenerator& map)
    {
        struct Edge {int x,y,ex,ey,level;};
        std::vector<Edge> edges;
        std::map<std::tuple<int,int,int>,int> starts;
        const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        ForCells(map,[&](MapCell*c,int x,int y){
            if(c->Level<4 || c->SlopeIndex || !map.IsPlaceholderTile(c))return;
            const int vx[4]={x,x+1,x+1,x},vy[4]={y,y,y+1,y+1};
            for(int d=0;d<4;++d) {
                const auto*n=map.GetCellAt(x+dx[d],y+dy[d]);
                if(!n || !map.IsPlaceholderTile(n) || n->Level!=c->Level-4)continue;
                starts[{vx[d],vy[d],c->Level}]=static_cast<int>(edges.size());
                edges.push_back({vx[d],vy[d],vx[(d+1)%4],vy[(d+1)%4],c->Level});
            }
        });
        std::vector<uint8_t> seen(edges.size(),0);int result=0;
        for(size_t root=0;root<edges.size();++root) {
            if(seen[root])continue;
            std::vector<std::pair<int,int>> directions;int i=static_cast<int>(root);
            while(!seen[i]) {
                seen[i]=1;const auto&e=edges[i];directions.emplace_back(e.ex-e.x,e.ey-e.y);
                const auto next=starts.find({e.ex,e.ey,e.level});if(next==starts.end())break;i=next->second;
            }
            for(size_t j=0;j+12<=directions.size();++j) {
                std::set<std::pair<int,int>> unique;int run=1,longest=1,turns=0;
                for(size_t k=j;k<j+12;++k) {
                    unique.insert(directions[k]);
                    if(k==j)continue;
                    if(directions[k]==directions[k-1])++run;else{run=1;++turns;}
                    longest=(std::max)(longest,run);
                }
                if(unique.size()!=2 || longest>3 || turns<5)continue;
                const auto u=*unique.begin(),v=*unique.rbegin();
                result+=u.first*v.first+u.second*v.second==0;
            }
        }
        return result;
    }

    void LandContentVisibility()
    {
        using namespace MapGenConnections;
        Snapshot scene;
        const XY start{10, 10};
        scene.startingPoints.push_back(start);
        ForEachStartingViewCell(start, [&](XY at) { scene.cells.emplace(at, Cell{}); });
        scene.cells[{14, 14}].level = 4;
        scene.cells[{5, 4}].level = 4;
        scene.cells[{30, 30}] = {0, 0, 4, 0, false, false, false, 102};
        scene.cells[{31, 31}].level = 6;
        scene.cells[{30, 35}] = {0, 0, 4, 0, false, false, false, 27};
        scene.cells[{32, 37}].level = 8;
        scene.foundations.push_back({{40, 40}, {40, 41}, {41, 40}, {41, 41}});
        for (const auto at : scene.foundations.back()) scene.cells[at].level = 4;
        scene.cells[{42, 43}].level = 8;

        XY hidden;
        Check(!TerrainViewBlocked(scene, start, 0) && StartingViewBlocked(scene, start, &hidden) && hidden == XY{12, 12},
              "the corner of the 5x5 starting area can be hidden even when its anchor is visible");
        const auto covered = CheckScene(scene);
        Check(covered.Count("starting_area_occluded") == 1 && covered.Count("ore_occluded") == 2
            && covered.Count("building_occluded") == 1, "visibility checks every starting, mineral and foundation cell");
        Check(CheckScene(Crop(scene, 12, 12, 14, 14)).Count("starting_area_occluded") == 1,
              "a transaction window still protects the outer starting cell when the anchor is outside");
        const auto limits = TerrainViewHeightLimits(scene);
        for (const auto at : {XY{14, 14}, XY{31, 31}, XY{32, 37}, XY{42, 43}}) {
            auto& level = scene.cells.at(at).level;
            Check(limits.at(at) == level-1, "relief keeps the foreground below the same threshold as the audit");
            --level;
        }
        const auto visible = CheckScene(scene);
        Check(visible.Count("starting_area_occluded") == 0 && visible.Count("ore_occluded") == 0
            && visible.Count("building_occluded") == 0, "one level below the threshold keeps all three kinds of content visible");
    }

    void FinishedCliffCornerMerging()
    {
        using namespace MapGenConnections;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map, 0);
        Prepare(*map);
        auto native = map->CaptureTerrainConnections();
        const int cliff = map->shoreTileIndex_;
        map->config_.terrainWavePercent = 0;
        while (MapGenLandformOutline::WaveSite(RandomMapGenerator::CoordHash(70,70,map->config_.mapRngSeed),
            map->config_.CliffWave())) ++map->config_.mapRngSeed;
        const auto shoulders = [](const Snapshot& scene, const Audit& audit) {
            CliffStyleScorer scorer(true);
            const auto runs = scorer.Score(scene,audit);
            std::set<CliffShoulderPair> pairs;
            for (const auto& run : runs) if (run.adjacentShoulders) pairs.insert(*run.adjacentShoulders);
            return pairs;
        };
        constexpr auto finish = RandomMapGenerator::CliffContourPass::CornerRepeats;
        for (bool vertical : {false, true}) {
            const auto at = [&](int x, int y) -> XY { return vertical ? XY{70+y, 70+x} : XY{70+x, 70+y}; };
            const int smallSlot = vertical ? 22 : 2, largeSlot = vertical ? 21 : 1;
            const int cap = vertical ? 40 : 39, straight = vertical ? 18 : 8;
            const auto makeWall = [&](bool largePairTail, bool startsLarge, bool wet = false) {
                Snapshot scene;
                scene.shapes = native.shapes;
                const int endX = largePairTail ? 5 : 3, endY = largePairTail ? 4 : 2;
                for (int y = -1; y <= endY; ++y) for (int x = 0; x <= endX; ++x) {
                    if (!x && y >= 2) continue;
                    const bool high = y <= (std::min)(x,endY-1);
                    scene.cells[at(x,y)] = {wet && !high ? map->WaterFillTile() : 0,0,high ? 4 : 0};
                }
                const auto stamp = [&](int x, int y, int slot) {
                    const int tileset = wet && slot <= 22 ? map->waterCliffsIndex_ : cliff;
                    const auto& art = scene.shapes.at(tileset+slot-1);
                    const auto anchor = at(x,y);
                    for (const auto& frame : art.frames)
                        scene.cells[{anchor.first+frame.x, anchor.second+frame.y}] = {art.tile,frame.sub,frame.z};
                };
                stamp(0,-1,vertical ? 26 : 38);
                if (startsLarge) stamp(0,0,largeSlot);
                else {
                    stamp(0,0,smallSlot);
                    stamp(1,0,cap);
                    stamp(1,1,smallSlot);
                }
                if (largePairTail) {
                    stamp(2,1,cap);
                    stamp(2,2,largeSlot);
                    stamp(4,3,straight);
                    stamp(5,3,straight);
                } else {
                    stamp(2,1,straight);
                    stamp(3,1,straight);
                }
                return scene;
            };
            auto scene = makeWall(false,false);
            auto prior = CheckScene(scene);
            if (prior.HardErrors()) std::printf("%s\n", prior.Json().c_str());
            Check(prior.HardErrors() == 0, "small-corner pair starts with complete native ports");
            Check(shoulders(scene,prior).size() == 1, "the completed-map audit sees a close pair of small corners");
            Check(map->RefineCliffContours(scene,prior,finish) > 0,
                  "the exact small-corner merge runs at zero wave even at an anchor rejected by the scenic lottery");
            Check(scene.cells.at(at(0,0)).tile == cliff + largeSlot - 1 && shoulders(scene,prior).empty()
                && scene.cells.at(at(1,0)).level == 4 && CheckScene(scene).HardErrors() == 0,
                "the large corner preserves both outside connections and the vacated upper cell");

            auto againstLarge = makeWall(true,false);
            prior = CheckScene(againstLarge);
            const auto beforePairs = shoulders(againstLarge,prior);
            if (prior.HardErrors()) std::printf("%s\n", prior.Json().c_str());
            Check(prior.HardErrors() == 0 && beforePairs.size() == 1, "small pair beside a large corner has just one repeat");
            map->RefineCliffContours(againstLarge,prior,finish);
            const auto afterPairs = shoulders(againstLarge,prior);
            Check(CheckScene(againstLarge).HardErrors() == 0
                && std::includes(beforePairs.begin(),beforePairs.end(),afterPairs.begin(),afterPairs.end()),
                "a small pair is never exchanged for a new adjacent large pair");

            auto largePair = makeWall(true,true);
            prior = CheckScene(largePair);
            if (prior.HardErrors()) std::printf("%s\n", prior.Json().c_str());
            Check(prior.HardErrors() == 0 && shoulders(largePair,prior).size() == 1,
                "the completed-map audit also sees a legal pair of large corners");
            Check(map->RefineCliffContours(largePair,prior,finish) > 0 && shoulders(largePair,prior).empty()
                && CheckScene(largePair).HardErrors() == 0,
                "an existing large pair can be broken without creating a new small pair");

            auto wet = makeWall(false,false,true);
            prior = CheckScene(wet);
            if (prior.HardErrors()) std::printf("%s\n", prior.Json().c_str());
            Check(prior.HardErrors() == 0 && shoulders(wet,prior).size() == 1, "a wet pair has the same corner geometry");
            Check(map->RefineCliffContours(wet,prior,finish) > 0 && shoulders(wet,prior).empty()
                && wet.cells.at(at(0,0)).tile == map->waterCliffsIndex_ + largeSlot - 1
                && CheckScene(wet).HardErrors() == 0,
                "the exact merge uses the native wet corner and keeps its water foot connected");

            auto wetLargePair = makeWall(true,true,true);
            prior = CheckScene(wetLargePair);
            Check(prior.HardErrors() == 0 && shoulders(wetLargePair,prior).size() == 1,
                "the wide wet corners also repeat along the real wet-wall ports");
            Check(map->RefineCliffContours(wetLargePair,prior,finish) > 0 && shoulders(wetLargePair,prior).empty()
                && CheckScene(wetLargePair).HardErrors() == 0,
                "a wide wet pair can be broken while keeping its water foot and native ports legal");
        }

        for (bool back : {true,false}) {
            Snapshot diagonal;
            diagonal.shapes = native.shapes;
            for (int y = 69; y <= 73; ++y) for (int x = 67; x <= 72; ++x)
                diagonal.cells[{x,y}].level = ((x >= 70 || y >= 71) == back) ? 4 : 0;
            const auto stamp = [&](int x, int y, int slot) {
                const auto& art = diagonal.shapes.at(cliff+slot-1);
                for (const auto& frame : art.frames)
                    diagonal.cells[{x+frame.x,y+frame.y}] = {art.tile,frame.sub,frame.z};
            };
            stamp(70,69,back ? 38 : 18);
            stamp(70,70,back ? 33 : 12);
            stamp(69,70,back ? 29 : 34);
            stamp(69,71,back ? 33 : 13);
            stamp(68,71,back ? 26 : 8);
            stamp(67,71,back ? 26 : 8);
            auto prior = CheckScene(diagonal);
            if (prior.HardErrors()) std::printf("%s\n", prior.Json().c_str());
            AuditCliffStyle(diagonal,prior);
            Check(prior.HardErrors() == 0 && prior.Count("cliff_adjacent_corner_repeat") == 1,
                "the audit sees diagonally repeated small corners even with different textures");
            const int changed = map->RefineCliffContours(diagonal,prior,finish);
            const auto after = CheckScene(diagonal);
            const bool hasLargeDiagonal = std::any_of(after.pieces.begin(),after.pieces.end(),[&](const Placement& piece) {
                const int slot = piece.tile-cliff+1;
                return piece.complete && (back ? slot >= 31 && slot <= 32 : slot >= 9 && slot <= 11);
            });
            Check(changed > 0 && shoulders(diagonal,after).empty() && after.HardErrors() == 0 && hasLargeDiagonal,
                "the diagonal small-corner pair fits a single large native corner");
        }
    }

    void ArtVarietyReference()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(869380406u,0,100,60);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"art feedback terrain initializes");LoadRampAttrs(*map);
        const auto root=rampDir.parent_path().parent_path().parent_path();
        std::ifstream in(root/"MapGenerator"/"Tests"/"Fixtures"/"869380406-art-input.txt");
        int width,height,base;in>>width>>height>>base;map->baseLevel_=base;
        Check(width==100 && height==150,"art fixture dimensions match original feedback");
        int x,y,t,h,l,sl;while(in>>x>>y>>t>>h>>l>>sl) {
            auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=h;c->Level=l;c->SlopeIndex=sl;
            c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y)=WorkCell();
        }
        Check(in.eof(),"art fixture loads completely");
        std::set<std::pair<int,int>> brokenWater;
        const auto source=map->CaptureTerrainConnections();
        for(const auto& p:MapGenConnections::Check(source).pieces) {
            const auto& s=source.shapes.at(p.tile);
            if(p.complete || (s.kind!=MapGenConnections::Kind::Water && s.kind!=MapGenConnections::Kind::Shore)
                || (s.kind==MapGenConnections::Kind::Water && (s.slot==7 || s.slot==8 || s.slot==14)))continue;
            for(const auto& f:s.frames) {
                const auto c=source.cells.find({p.x+f.x,p.y+f.y});
                if(c!=source.cells.end() && c->second.tile==p.tile && c->second.sub==f.sub)brokenWater.emplace(c->first);
            }
        }
        std::vector<std::pair<MapCell*,MapCell>> protectedArt;
        ForCells(*map,[&](MapCell*c,int x,int y){if(((map->IsWaterTile(c) || map->IsShoreTile(c)) && !brokenWater.count({x,y})) || map->IsRampArtCell(c) || c->SlopeIndex)protectedArt.emplace_back(c,*c);});
        const auto rng=map->RNG();map->RefineConnectedTiles(false);
        for(const auto&p:protectedArt)Check(p.first->IsoTileTypeIndex==p.second.IsoTileTypeIndex
            && p.first->Height==p.second.Height && p.first->Level==p.second.Level && p.first->SlopeIndex==p.second.SlopeIndex,
            "art path replacements preserve exact water and ramp frames");
        for(const auto& at:brokenWater)CheckCompleteTerrainImage(*map,at.first,at.second);
        map->RefineCliffContours();
        int large=0,smallCorners=0;
        ForCells(*map,[&](MapCell*c,int,int){if(!c->Height){large+=c->IsoTileTypeIndex==map->shoreTileIndex_;smallCorners+=c->IsoTileTypeIndex==map->shoreTileIndex_+1;}});
        std::printf("art variety large-C1=%d small-C2=%d\n",large,smallCorners);
        Check(large>0 && large*3>=smallCorners,"legal large corners have a substantial share of the frozen map");
        std::vector<int> facade;int last=-1;for(const auto xy:{std::pair<int,int>{146,190},{147,189},{148,188},{149,187}}) {
            const auto*c=map->GetCellAt(xy.first,xy.second);
            Check(c->IsoTileTypeIndex!=last,"C12 facade variants differ even when junction caps separate them");last=c->IsoTileTypeIndex;facade.push_back(last);
        }
        Check(facade[0]!=facade[2] || facade[1]!=facade[3],"four facade pieces do not repeat the same two-piece word across caps");
        for(bool transpose:{false,true}) {
            const int x=transpose?209:197,y=transpose?158:176;int run=0,longest=0;
            for(int k=0;k<12;++k) {
                const auto*c=map->GetCellAt(x+(transpose?0:2*k),y+(transpose?2*k:0));
                const int slot=c?c->IsoTileTypeIndex-map->shoreTileIndex_+1:0;
                const bool wide=transpose?slot>=15 && slot<=17:slot>=5 && slot<=7;
                run=wide && c->Height==0?run+1:0;longest=(std::max)(longest,run);
            }
            std::printf("art variety transpose=%d longest-wide=%d\n",transpose,longest);
            Check(longest<5,"reported ten-cell strips lose the five consecutive wide pieces");
        }
        map->FinalTerrainAudit();Check(map->terrainAudit_.cliffPartial==0,"refined paths contain complete cliff pieces");CheckHeightRange(*map);
        const auto hash=Fingerprint(*map);map->RefineCliffContours(true);Check(hash==Fingerprint(*map),"a settled cliff contour is idempotent");
        R250Random expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"art refinement preserves the main random stream");
        std::filesystem::create_directories(root/"MapGenerator"/"Release"/"VarietyQA");
        std::ofstream dump(root/"MapGenerator"/"Release"/"VarietyQA"/"869380406-after.txt");
        ForCells(*map,[&](MapCell*c,int cx,int cy){dump<<cx<<' '<<cy<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
    }

    std::multiset<std::tuple<int,int,int,int,int>> CoastOpenPorts(RandomMapGenerator& map)
    {
        struct End {int x,y,d,side;};std::map<int,std::vector<End>> links;
        const auto ini=rampDir.parent_path().parent_path()/"ConnectedTileDrawer.ini";
        for(int k=0;k<26;++k) {
            const std::wstring section=L"Shore."+std::to_wstring(k);wchar_t tiles[80]={};
            GetPrivateProfileStringW(section.c_str(),L"TileIndices",L"",tiles,80,ini.c_str());
            std::vector<End> ends;
            for(int e=0;e<2;++e) {
                const auto key=L"ConnectionPoint"+std::to_wstring(e);wchar_t xy[40]={},side[20]={};End end{};
                GetPrivateProfileStringW(section.c_str(),key.c_str(),L"",xy,40,ini.c_str());swscanf_s(xy,L"%d,%d",&end.x,&end.y);
                end.d=GetPrivateProfileIntW(section.c_str(),(key+L".Direction").c_str(),0,ini.c_str())/2;
                GetPrivateProfileStringW(section.c_str(),(key+L".Side").c_str(),L"Front",side,20,ini.c_str());end.side=std::wstring(side)==L"Back"?2:1;
                ends.push_back(end);
            }
            std::wstring values=tiles;size_t from=0;
            while(from<values.size()){const auto to=values.find(L',',from);links[std::stoi(values.substr(from,to-from))+1]=ends;if(to==std::wstring::npos)break;from=to+1;}
        }
        using Key=std::tuple<int,int,int,int,int>;std::multiset<Key> ports;std::set<std::tuple<int,int,int>> seen;
        ForCells(map,[&](MapCell*c,int x,int y){
            if(!map.IsShoreTile(c))return;const auto*a=map.TileCellAttrAt(c->IsoTileTypeIndex,0);
            if(!a || !a->cellsInX || !a->cellsInY)return;
            const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX,slot=c->IsoTileTypeIndex-map.shorePieces_+1;
            if(!seen.emplace(ax,ay,slot).second)return;
            for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                const int sub=xx+yy*a->cellsInX;if(!map.TileCellHasFrame(c->IsoTileTypeIndex,sub))continue;
                const auto*n=map.GetCellAt(ax+xx,ay+yy);
                if(!n || n->IsoTileTypeIndex!=c->IsoTileTypeIndex || n->Height!=sub || n->Level!=c->Level)return;
            }
            for(const auto&e:links[slot])ports.emplace(ax+e.x,ay+e.y,e.d,e.side,c->Level);
        });
        const int dx[]={0,1,0,-1},dy[]={-1,0,1,0};std::multiset<Key> open;
        for(const auto&p:ports) {
            const auto [x,y,d,side,level]=p;if(!ports.count({x+dx[d],y+dy[d],d^2,side,level}))open.insert(p);
        }
        return open;
    }

    int StraightWindows(RandomMapGenerator& map,int limit=7)
    {
        int result=0;
        ForCells(map,[&](MapCell*c,int x,int y){
            if(c->Level<4 || !map.IsPlaceholderTile(c))return;
            for(const auto d:{std::pair<int,int>{0,-1},{1,0},{0,1},{-1,0}}) {
                const int ux=-d.second,uy=d.first;const auto*low=map.GetCellAt(x+d.first,y+d.second);
                if(!low || low->Level!=c->Level-4 || !map.IsPlaceholderTile(low))continue;
                const auto*prev=map.GetCellAt(x-ux,y-uy);const auto*prevLow=map.GetCellAt(x-ux+d.first,y-uy+d.second);
                if(prev && prevLow && prev->Level==c->Level && prevLow->Level==low->Level && map.IsPlaceholderTile(prev) && map.IsPlaceholderTile(prevLow))continue;
                int length=0;
                for(int i=0;i<map.size_.workSide;++i) {
                    const auto*hi=map.GetCellAt(x+i*ux,y+i*uy);const auto*lo=map.GetCellAt(x+i*ux+d.first,y+i*uy+d.second);
                    if(!hi || !lo || hi->Level!=c->Level || lo->Level!=low->Level || !map.IsPlaceholderTile(hi) || !map.IsPlaceholderTile(lo))break;
                    ++length;
                }
                result+=(std::max)(0,length-limit);
            }
        });return result;
    }

    void StraightContourRefinement()
    {
        auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);Prepare(*map,3742);
        ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;c->Level=x>=65 && x<93 && y>=65 && y<90?4:0;});
        const auto rng=map->RNG();const int before=StraightWindows(*map);map->VaryCliffRuns();const int after=StraightWindows(*map);
        std::printf("straight contour windows %d -> %d\n",before,after);
        Check(before>0 && after*2<before,"heightfield refinement removes most long straight windows before cliff art selection");
        R250Random expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"straight contour detection preserves main random stream");
        map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->RepairRampCliffCorners();map->FinalTerrainAudit();
        Check(map->terrainAudit_.cliffPartial==0,"reshaped straight contours accept complete legal cliff pieces");
        // Height windows measure the raster before native cliff tiles are
        // fitted. The fitter scores from six cells, and the completed-map
        // audit applies its own limit to the connected native ports.
        map->RefineCliffContours();
        map->RefineCliffContours(true);
        const auto scene = map->CaptureTerrainConnections();
        auto audit = MapGenConnections::Check(scene);
        MapGenConnections::AuditCliffStyle(scene, audit);
        Check(audit.Count("cliff_direction_run")==0,"finished native cliff contours pass straight-run review");
    }

    int ShoreFragments(RandomMapGenerator& map,int cx=-1,int cy=-1,int radius=-1)
    {
        std::set<std::tuple<int,int,int>> seen;int result=0;
        ForCells(map,[&](MapCell*c,int x,int y){
            if(!map.IsShoreTile(c))return;const auto*a=map.TileCellAttrAt(c->IsoTileTypeIndex,0);
            if(!a || a->cellsInX<1 || a->cellsInY<1)return;
            const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX;
            if(radius>=0 && (std::abs(ax-cx)>radius || std::abs(ay-cy)>radius))return;
            if(!seen.emplace(ax,ay,c->IsoTileTypeIndex).second)return;
            for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                const int sub=xx+yy*a->cellsInX;if(!map.TileCellHasFrame(c->IsoTileTypeIndex,sub))continue;
                const auto*n=map.GetCellAt(ax+xx,ay+yy);
                if(!n || n->IsoTileTypeIndex!=c->IsoTileTypeIndex || n->Height!=sub || n->Level!=c->Level){++result;return;}
            }
        });return result;
    }

    void BeachLATReference()
    {
        auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);Prepare(*map,19);
        ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Height=0;c->Level=0;c->SlopeIndex=0;});
        const int tile=map->shorePieces_+40;const auto*a=map->TileCellAttrAt(tile,0);
        for(int y=0;y<a->cellsInY;++y)for(int x=0;x<a->cellsInX;++x) {
            const int sub=x+y*a->cellsInX;if(!map->TileCellHasFrame(tile,sub))continue;
            auto*c=map->GetCellAt(75+x,75+y);c->IsoTileTypeIndex=tile;c->Height=static_cast<uint8_t>(sub);
        }
        const auto original = map->CaptureTerrainConnections();
        const auto beach = MapGenConnections::ShoreBeachCells(original);
        Check(!beach.empty(), "occupied shoreline subframes reserve their adjoining dry ground");
        if (!beach.empty()) {
            const auto at = beach.begin()->first;
            auto higher = original;
            ++higher.cells.at(at).level;
            Check(!MapGenConnections::ShoreBeachCells(higher).count(at), "a higher plane does not become the shore's GreenTile apron");
            auto crossing = original;
            crossing.cells.at(at).tile = map->waterBridgeIndex_;
            Check(!MapGenConnections::ShoreBeachCells(crossing).count(at), "a native shallow crossing owns its shore footprint");
        }
        const auto rng=map->RNG();map->EnsureShoreBeach();int transitions=0;
        Check(MapGenConnections::Check(map->CaptureTerrainConnections()).Count("beach_missing") == 0,
            "the painter and auditor agree on every same-level apron cell");
        ForCells(*map,[&](MapCell*c,int,int){if(c->IsoTileTypeIndex>=map->clearToGreenLatIndex_ && c->IsoTileTypeIndex<map->clearToGreenLatIndex_+16)++transitions;});
        Check(transitions>0,"new beach strip immediately receives LAT transitions");
        const auto hash=Fingerprint(*map);map->EnsureShoreBeach();Check(hash==Fingerprint(*map),"beach LAT refresh is idempotent");
        R250Random before=rng,after=map->RNG();Check(before.Next()==after.Next(),"beach LAT refresh consumes no random numbers");

        using namespace MapGenConnections;
        auto corner = original;
        corner.cells.clear();
        const int shore = map->shorePieces_ + 15;
        const auto& shape = corner.shapes.at(shore);
        for (const auto& f : shape.frames)
            corner.cells.emplace(XY{131 + f.x, 128 + f.y}, Cell{shore, f.sub, 2 + f.z});
        for (const XY at : {XY{131, 127}, XY{132, 127}, XY{131, 130}})
            corner.cells.emplace(at, Cell{corner.beachTile, 0, 2, 0, false, true});
        const auto rejected = MapGenConnections::Check(corner);
        Check(rejected.Count("shore_water_side") == 2 && std::any_of(rejected.issues.begin(), rejected.issues.end(), [](const Issue& issue) {
            return issue.hard && issue.code == "shore_water_side" && issue.x == 131 && issue.y == 128;
        }), "the wet side of native Shore16 cannot open directly onto GreenTile");
        for (const XY at : {XY{131, 127}, XY{132, 127}})
            corner.cells.at(at) = Cell{map->waterTileIndex_ + 8, 0, 2};
        Check(MapGenConnections::Check(corner).Count("shore_water_side") == 0,
            "native water supports the wet side while GreenTile supports the dry side");
    }

    void WaterfallReference()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        for(int theater:TestTheaters())for(int family=0;family<4;++family)for(int interior:{0,1,2,3,4,5,6,13}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,123,theater);
            const bool horizontal=family>=2,front=family==0 || family==2;const int width=interior+4,depth=front?4:2;
            ForCells(*map,[&](MapCell*c,int x,int y){
                const int u=(horizontal?x:y)-75,v=(horizontal?y:x)-75;
                c->IsoTileTypeIndex=u>=1 && u<width-1?map->waterTileIndex_+8:0;
                c->Height=0;c->SlopeIndex=0;c->Level=(front?v<2:v>=0)?4:0;
            });
            const auto rng=map->RNG();Check(map->BuildWaterfallMouth(75,75,family,interior,0,1),"waterfall caps and optional interior fit the reference river");
            std::vector<std::pair<MapCell*,MapCell>> images;
            std::set<std::tuple<int,int,int>> anchors;int counts[4]={};
            ForCells(*map,[&](MapCell*c,int x,int y){
                const int slot=c->IsoTileTypeIndex-map->waterFamily4Base_[family];if(slot<0 || slot>=4)return;
                images.emplace_back(c,*c);const auto*a=map->TileCellAttrAt(c->IsoTileTypeIndex,0);
                const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX;
                if(anchors.emplace(ax,ay,c->IsoTileTypeIndex).second)++counts[slot];
                for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                    const int sub=xx+yy*a->cellsInX;const auto*f=map->TileCellAttrAt(c->IsoTileTypeIndex,sub);if(!f || !f->hasFrame)continue;
                    const auto*n=map->GetCellAt(ax+xx,ay+yy);
                    Check(n && n->IsoTileTypeIndex==c->IsoTileTypeIndex && n->Height==sub && n->Level==f->heightOffset,"waterfall retains every subframe and its exact real TMP elevation");
                }
            });
            Check(counts[0]==1 && counts[3]==1 && counts[1]+2*counts[2]==interior,
                "one pair of caps encloses the requested interior span, including zero");
            int nextMiddle = 77, previousWidth = 0;
            for (const auto& [ax, ay, tile] : anchors) {
                const int middleWidth = tile - map->waterFamily4Base_[family];
                if (middleWidth != 1 && middleWidth != 2) continue;
                Check((horizontal ? ax : ay) == nextMiddle && middleWidth != previousWidth,
                    "waterfall middles alternate between one and two cells without gaps");
                nextMiddle += middleWidth;
                previousWidth = middleWidth;
            }
            const auto at=[&](int u,int v){return map->GetCellAt(75+(horizontal?u:v),75+(horizontal?v:u));};
            for(int side:{0,width-2})for(int v:{-2,depth}) {
                auto*c=at(side,v);Check(map->IsShoreTile(c),"each waterfall cap has shore art at both water levels");
                CheckCompleteTerrainImage(*map,c->MapCoords&0xFFFF,static_cast<uint32_t>(c->MapCoords)>>16);
            }
            for(int u:{-2,width})Check(!map->IsCliffFamilyTile(at(u,front?1:0)),"waterfall assembly leaves cliff choice to the connection graph");
            map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();
            for(const auto&p:images)Check(p.first->IsoTileTypeIndex==p.second.IsoTileTypeIndex && p.first->Height==p.second.Height
                && p.first->Level==p.second.Level,"waterfall images survive cliff cleanup, hills, LAT and attribute recalculation");
            std::printf("waterfall theater=%d family=%d interior=%d caps=%d/%d middles=%d/%d\n",theater,family,interior,counts[0],counts[3],counts[1],counts[2]);
            if(!theater) {
                std::ofstream dump(root/"MapGenerator"/"Release"/"WaterfallQA"/("reference-"+std::to_string(family)+"-"+std::to_string(interior)+".txt"));
                ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            }
            // Rejected artwork placement must leave both terrain and RNG intact.
            auto*block=at(1,0);block->OverlayTypeIndex=1;const auto hash=Fingerprint(*map);const auto random=map->RNG();
            Check(!map->BuildWaterfallMouth(75,75,family,interior,0,1) && hash==Fingerprint(*map),"occupied waterfall placement rolls back without partial writes");
            R250Random before=random,after=map->RNG();Check(before.Next()==after.Next(),"rejected waterfall placement preserves RNG");
        }
    }

    void WideWaterfallDividers()
    {
        const std::filesystem::path output("MapGenerator/Release/RiverVariety1122");
        constexpr int origin = 75;
        for (int family = 0; family < 4; ++family) {
            auto map = std::make_unique<RandomMapGenerator>();
            LoadTheaterFixture(*map, 0);
            Prepare(*map, 123, 0);
            const bool horizontal = family >= 2, front = family % 2 == 0;
            const int width = family == 0 ? 20 : 14;
            const auto site = RandomMapGenerator::RiverFallSite{origin, origin, width, family};
            const auto divider = map->PlanRiverFallDivider(site);
            const int depth = front ? 4 : 2;
            if (family == 0) {
                std::set<int> widths, centers;
                for (int x = origin; x < origin + 16; ++x) {
                    const auto ridge = map->PlanRiverFallDivider({x, origin, width, family});
                    widths.insert(ridge.width);
                    centers.insert(2 * ridge.offset + ridge.width - width);
                }
                Check(widths.size() >= 3 && centers.size() >= 3,
                    "waterfall dividers vary in width and lateral position across sites");
            }
            const auto at = [&](int u, int v) {
                return MapGenConnections::XY{origin + (horizontal ? u : v), origin + (horizontal ? v : u)};
            };
            ForCells(*map, [&](MapCell* cell, int x, int y) {
                const int u = (horizontal ? x : y) - origin, v = (horizontal ? y : x) - origin;
                cell->IsoTileTypeIndex = u > 0 && u < width - 1 ? map->WaterFillTile() : 0;
                cell->Height = cell->SlopeIndex = 0;
                cell->Level = (front ? v < 2 : v >= 0) ? 4 : 0;
            });

            const auto tip = at(divider.offset, -1);
            auto* blocked = map->GetCellAt(tip.first, tip.second);
            blocked->OverlayTypeIndex = 1;
            const auto saved = Fingerprint(*map);
            Check(!map->BuildWaterfallMouth(origin, origin, family, width - 4, 0, 1, divider)
                && Fingerprint(*map) == saved, "a blocked divider rejects the whole draft");
            blocked->OverlayTypeIndex = -1;

            RandomMapGenerator::RiverFallDivider applied{};
            const bool placed = map->BuildRiverFallMouth(site, 0, &applied);
            Check(placed && applied.width == divider.width && applied.offset == divider.offset,
                "the shared mouth builder places the chosen native rock divider");
            if (!placed) continue;
            if (family == 0) {
                auto scene = map->CaptureTerrainConnections();
                constexpr int shift = 12;
                const auto upper = RandomMapGenerator::RiverFallSite{site.x+shift,site.y,site.width,site.family};
                // Set up a second mouth from the real native frames. This
                // test supplies an existing reach proof and probes the art
                // validation that must still run for each new draft.
                for (int v = -2; v <= depth+2; ++v) for (int u = -2; u <= width+2; ++u) {
                    const auto source = at(u,v);
                    const auto cell = scene.cells.find(source);
                    const auto target = scene.cells.find({source.first+shift,source.second});
                    if (cell == scene.cells.end() || target == scene.cells.end()) continue;
                    target->second = cell->second;
                    target->second.level += 4;
                }
                const auto oldWitness = map->riverFallWitness_;
                map->riverFallWitness_.upper = upper;
                map->riverFallWitness_.lower = site;
                map->riverFallWitness_.low = 0;
                map->riverFallWitness_.upperDivider = map->riverFallWitness_.lowerDivider = applied;
                std::optional<RandomMapGenerator::RiverFallFlow> flow = RandomMapGenerator::RiverFallFlow{true,18};
                Check(map->RiverFallChainIntact(scene,nullptr,&flow),"a cached reach still accepts two complete native mouths");
                scene.cells.at({upper.x,upper.y}).tile = 0;
                Check(!map->RiverFallChainIntact(scene,nullptr,&flow),"a cached reach cannot hide a missing waterfall mouth");
                map->riverFallWitness_ = oldWitness;
            }
            const int waterfall = map->waterFamily4Base_[family];
            const auto capsIntact = [&](const MapGenConnections::Audit& proof) {
                int startCaps = 0, endCaps = 0;
                for (const auto& piece : proof.pieces) {
                    if (!piece.complete) continue;
                    startCaps += piece.tile == waterfall + (horizontal ? 0 : 3);
                    endCaps += piece.tile == waterfall + (horizontal ? 3 : 0);
                }
                return startCaps == 2 && endCaps == 2;
            };
            const auto ridgeIntact = [&] {
                for (int u = divider.offset; u < divider.offset + divider.width; ++u) {
                    const auto crest = at(u, front ? 1 : 0);
                    const auto* cell = map->GetCellAt(crest.first, crest.second);
                    if (!cell || cell->Level != 4 || cell->IsoTileTypeIndex < map->shoreTileIndex_
                        || cell->IsoTileTypeIndex >= map->shoreTileIndex_ + 40) return false;
                }
                return true;
            };
            const auto hasBend = [&](int start, int step) {
                constexpr int bendSlots[] = {5, 6, 13, 14, 21, 22, 29, 30};
                for (int v = start; v != start + 5 * step; v += step)
                    for (int u = divider.offset - 3; u < divider.offset + divider.width + 3; ++u) {
                        const auto pos = at(u, v);
                        const int slot = map->GetCellAt(pos.first, pos.second)->IsoTileTypeIndex - map->shorePieces_ + 1;
                        if (std::find(std::begin(bendSlots), std::end(bendSlots), slot) != std::end(bendSlots))
                            return true;
                    }
                return false;
            };
            const auto audit = map->AuditTerrainConnections();
            Check(capsIntact(audit) && ridgeIntact(), "two native openings share a single rock divider");
            Check(hasBend(-1, -1) && hasBend(depth, 1),
                "both planes use a native coastal bend rather than enclosing a rectangular ridge");
            Check(audit.Count("waterfall_body") == 0 && audit.Count("waterfall_water_plane") == 0,
                "the split has complete waterfalls at the two shared water levels");
            const auto checkJoins = [&](const MapGenConnections::Audit& proof) {
                return std::none_of(proof.issues.begin(), proof.issues.end(), [&](const auto& issue) {
                    if (!issue.hard) return false;
                    const int u = (horizontal ? issue.x : issue.y) - origin;
                    const int v = (horizontal ? issue.y : issue.x) - origin;
                    return u >= 2 && u < width - 2 && v >= -5 && v <= depth + 4;
                });
            };
            Check(checkJoins(audit), "native shore and cliff ports close at the internal dividers");
            map->RecalculateCellAttributes();
            map->PlanLandStructure();
            ReplayLegacySurface(*map);
            map->RecalculateCellAttributes();
            const auto final = map->AuditTerrainConnections();
            const bool intact = checkJoins(final) && capsIntact(final) && ridgeIntact();
            Check(intact, "the dividers survive native land and shore finishing");
            WriteConnectionState(*map, output / ("divider-" + std::to_string(family) + ".state"));
            std::printf("WIDE-WATERFALL family=%d width=%d divider=%d+%d intact=%d\n",
                family, width, divider.offset, divider.width, intact);
        }
    }

    void WaterfallDeltaReference()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        for(int direction:{0,2,4,6}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);auto cfg=Config(327u+direction,0,100,60);cfg.overrideMapWidth=cfg.overrideMapHeight=100;
            Check(map->GenerateMapBody(cfg),"delta fixture initializes");LoadRampAttrs(*map);map->genCode_=1;
            ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Height=0;c->Level=map->baseLevel_;c->SlopeIndex=0;});
            int x=95,y=95,ex=x,ey=y;if(direction==0)ex+=4;else if(direction==2)ey+=4;else if(direction==4)ex-=4;else ey-=4;
            bool success=false;double cx=x,cy=y;const auto old=Fingerprint(*map);
            map->GenerateDelta(1,x|(y<<16),ex|(ey<<16),direction,&success,&cx,&cy);
            int falls=0;ForCells(*map,[&](MapCell*c,int,int){for(int f=0;f<4;++f)falls+=c->IsoTileTypeIndex>=map->waterFamily4Base_[f] && c->IsoTileTypeIndex<map->waterFamily4Base_[f]+4;});
            std::printf("waterfall delta direction=%d success=%d frames=%d\n",direction,success,falls);
            if(!success)Check(old==Fingerprint(*map),"failed delta restores all original cells");else Check(falls>0,"successful delta contains its complete waterfall composition");
            std::ofstream dump(root/"MapGenerator"/"Release"/"WaterfallQA"/("delta-"+std::to_string(direction)+".txt"));
            ForCells(*map,[&](MapCell*c,int xx,int yy){dump<<xx<<' '<<yy<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
        }
    }

    int OpenWaterfallCliffPorts(RandomMapGenerator& map)
    {
        struct End {int x,y,d,side;};std::map<int,std::vector<End>> links;
        const auto ini=rampDir.parent_path().parent_path()/"ConnectedTileDrawer.ini";
        for(int index=0;index<25;++index) {
            const std::wstring section=L"CliffSet."+std::to_wstring(index);wchar_t tiles[128]={};
            GetPrivateProfileStringW(section.c_str(),L"TileIndices",L"",tiles,128,ini.c_str());
            std::vector<End> ends;
            for(int e=0;e<2;++e) {
                const auto key=L"ConnectionPoint"+std::to_wstring(e);wchar_t xy[40]={},side[20]={};End v{};
                GetPrivateProfileStringW(section.c_str(),key.c_str(),L"",xy,40,ini.c_str());swscanf_s(xy,L"%d,%d",&v.x,&v.y);
                v.d=GetPrivateProfileIntW(section.c_str(),(key+L".Direction").c_str(),0,ini.c_str())/2;
                GetPrivateProfileStringW(section.c_str(),(key+L".Side").c_str(),L"Front",side,20,ini.c_str());v.side=std::wstring(side)==L"Back"?2:1;ends.push_back(v);
            }
            wchar_t*token=nullptr;for(auto*v=wcstok_s(tiles,L",",&token);v;v=wcstok_s(nullptr,L",",&token))links[_wtoi(v)+1]=ends;
        }
        using Port=std::tuple<int,int,int,int,int>;std::set<Port> ports;std::set<std::tuple<int,int,int>> seen;
        std::vector<std::pair<int,int>> falls;
        const auto fall=[&](const MapCell*c) {if(!c)return false;for(int f=0;f<4;++f)if(c->IsoTileTypeIndex>=map.waterFamily4Base_[f] && c->IsoTileTypeIndex<map.waterFamily4Base_[f]+4)return true;return false;};
        ForCells(map,[&](MapCell*c,int x,int y){
            if(fall(c))falls.emplace_back(x,y);
            if(!c->Height)for(const auto& h:MapGenWoodBridges::Heads)if(c->IsoTileTypeIndex==map.woodBridgeSetIndex_+h.slot-1) {
                const auto* f=map.TileCellAttrAt(c->IsoTileTypeIndex,0);const int base=c->Level-(f?f->heightOffset:0);
                for(const auto& e:MapGenConnections::PortsFor(MapGenConnections::Kind::WoodBridge,h.slot))
                    ports.emplace(x+e.x,y+e.y,e.dir,e.side,base);
            }
            const bool wetCliff=c->IsoTileTypeIndex>=map.waterCliffsIndex_ && c->IsoTileTypeIndex<map.waterCliffsIndex_+28;
            if(wetCliff || map.IsBigRampPiece(c)) {
                const auto* a=map.TileCellAttrAt(c->IsoTileTypeIndex,0);
                const auto* f=map.TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                if(!a || a->cellsInX<1 || !f || !f->hasFrame)return;
                const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX;
                if(!seen.emplace(ax,ay,c->IsoTileTypeIndex).second)return;
                const int base=c->Level-f->heightOffset;
                const auto kind=wetCliff?MapGenConnections::Kind::WaterCliff:MapGenConnections::Kind::Ramp;
                const int slot=c->IsoTileTypeIndex-(wetCliff?map.waterCliffsIndex_:map.slopeSetPiecesIndex_)+1;
                for(const auto& e:MapGenConnections::PortsFor(kind,slot))
                    if(e.domain==MapGenConnections::Domain::Cliff)ports.emplace(ax+e.x,ay+e.y,e.dir,e.side,base+e.datum);
                return;
            }
            if(!map.IsCliffFamilyTile(c))return;
            const auto*a=map.TileCellAttrAt(c->IsoTileTypeIndex,0);if(!a || a->cellsInX<1)return;
            const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX,slot=c->IsoTileTypeIndex-map.shoreTileIndex_+1;
            if(!seen.emplace(ax,ay,c->IsoTileTypeIndex).second)return;
            const int base=c->Level-map.CliffSubCellZ(slot,c->Height);
            for(const auto&e:links[slot])ports.emplace(ax+e.x,ay+e.y,e.d,e.side,base);
        });
        const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};int open=0;
        for(const auto&p:ports) {
            const auto [x,y,d,side,base]=p;bool nearby=false;
            for(const auto&f:falls)if(std::abs(f.first-x)+std::abs(f.second-y)<=6)nearby=true;
            if(!nearby || ports.count({x+dx[d],y+dy[d],d^2,side,base}) || fall(map.GetCellAt(x+dx[d],y+dy[d])))continue;
            ++open;std::printf("waterfall cliff open (%d,%d) d%d side%d base%d\n",x,y,d,side,base);
        }
        return open;
    }

    void WaterfallTopologyReplay(bool live)
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto qa=root/"MapGenerator"/"Release"/"WaterfallTopologyQA";
        const bool capture=std::getenv("RMG_TOPOLOGY_CAPTURE")!=nullptr;
        for(uint32_t seed:{44359937u,44466421u}) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
            settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"waterfall topology UI seed initializes");LoadRampAttrs(*map);
            const auto fixture=root/"MapGenerator"/"Tests"/"Fixtures"/(std::to_string(seed)+"-waterfall-regions.bin");
            if(capture || live) {
                map->GenerateSpecialTerrain();map->PrepareWaterShores();
                if(!live) {
                std::ofstream out(fixture,std::ios::binary);const auto write=[&](const auto&v){out.write(reinterpret_cast<const char*>(&v),sizeof(v));};
                write(uint32_t(0x57545232));write(uint32_t(sizeof(R250Random)));write(map->baseLevel_);write(map->genCode_);write(map->size_.workSide);write(map->random25Flag_);write(map->rng_);
                out.write(reinterpret_cast<const char*>(map->workCells_),map->size_.workSide*map->size_.workSide*sizeof(WorkCell));
                std::vector<MapCell> cells;ForCells(*map,[&](MapCell*c,int,int){cells.push_back(*c);});write(uint32_t(cells.size()));out.write(reinterpret_cast<const char*>(cells.data()),cells.size()*sizeof(MapCell));
                write(uint32_t(map->decorativeTerrain_.size()));out.write(reinterpret_cast<const char*>(map->decorativeTerrain_.data()),map->decorativeTerrain_.size());Check(static_cast<bool>(out),"old pre-region state capture succeeds");
                }
            } else {
                std::ifstream in(fixture,std::ios::binary);const auto read=[&](auto&v){in.read(reinterpret_cast<char*>(&v),sizeof(v));};
                uint32_t magic=0,rngSize=0;int side=0;read(magic);read(rngSize);read(map->baseLevel_);read(map->genCode_);read(side);read(map->random25Flag_);
                Check(magic==0x57545232 && rngSize==sizeof(R250Random) && side==map->size_.workSide,"frozen waterfall input layout matches");
                if(!in || magic!=0x57545232)return;
                read(map->rng_);in.read(reinterpret_cast<char*>(map->workCells_),side*side*sizeof(WorkCell));
                uint32_t count=0;read(count);for(uint32_t i=0;i<count;++i){MapCell c;read(c);*map->GetCellAt(c.MapCoords&0xffff,static_cast<uint32_t>(c.MapCoords)>>16)=c;}
                read(count);map->decorativeTerrain_.resize(count);in.read(reinterpret_cast<char*>(map->decorativeTerrain_.data()),count);Check(static_cast<bool>(in),"terrain, work state, RNG and protection load completely");
            }
            const auto dump=[&](const char*stage) {
                if(!capture && std::string(stage)!="water")Check(IncompleteStructuralImages(*map)==0,"all effective cliff, slope, shore, water and waterfall cells have unique complete owners at every pipeline checkpoint");
                std::ofstream out(qa/((live?"Live-":capture?"Before-":"After-")+std::to_string(seed)+"-"+stage+".txt"));
                ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
                std::printf("topology seed=%u stage=%s fingerprint=%llu open=%d\n",seed,stage,Fingerprint(*map),OpenWaterfallCliffPorts(*map));
                if(!capture && std::string(stage)!="water") {
                    const auto scene=map->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);std::ofstream(qa/((live?"Live-":"After-")+std::to_string(seed)+"-"+stage+".json"))<<audit.Json();
                    int rampErrors=0;for(const auto& issue:audit.issues)if(issue.hard && issue.code=="cliff_port")for(const auto& p:audit.pieces) {
                        const auto& shape=scene.shapes.at(p.tile);
                        if(shape.kind==MapGenConnections::Kind::Ramp && std::abs(p.x-issue.x)+std::abs(p.y-issue.y)<=7){++rampErrors;break;}
                    }
                    std::printf("RAMP COVERAGE seed=%u stage=%s hard=%d ramp=%d\n",seed,stage,audit.HardErrors(),rampErrors);
                    Check(rampErrors==0,"every live and frozen ramp vicinity has closed cliff interfaces after every pipeline stage");
                }
            };
            dump("water");map->InitRegions();map->MakeRegions();dump("regions");
            if(!capture && !live && seed==44359937u)Check(WaterfallFootHasValidRole(*map,195,160),"the original waterfall foot has a complete paired facade and real exterior ground before ordinary hills");
            if(!capture && !live && seed==44466421u)for(int yy=111;yy<=112;++yy)for(int xx=99;xx<=100;++xx)
                Check(!map->IsCliffFamilyTile(map->GetCellAt(xx,yy)) && map->GetCellAt(xx,yy)->Level==4,"the frozen four-corner ring becomes flat ground before optional ordinary relief");
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();
            map->PlanLandStructure();dump("hills");ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();dump("final");
            map->FinalTerrainAudit();Check(map->terrainAudit_.cliffPartial==0,"reported waterfall maps retain complete cliff images");
            if(!capture) {
                Check(OpenWaterfallCliffPorts(*map)==0,"both reported waterfalls retain every cliff endpoint after the full pipeline");
                if(!live && seed==44359937u)Check(WaterfallFootHasValidRole(*map,195,160),"the repaired waterfall foot retains its valid native role through ordinary hills");
            }

        }
    }

    void WaterfallTopologyFeedback()
    {
        WaterfallTopologyReplay(false);
        WaterfallTopologyReplay(true);
    }

    void TerrainGeometryReplay(bool live)
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto qa=root/"MapGenerator"/"Release"/"TerrainGeometryQA";
        const bool capture=std::getenv("RMG_GEOMETRY_CAPTURE")!=nullptr;
        for(uint32_t seed:{49074546u,49297968u,49387281u}) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
            settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"waterfall topology UI seed initializes");LoadRampAttrs(*map);
            const auto fixture=root/"MapGenerator"/"Tests"/"Fixtures"/(std::to_string(seed)+"-geometry-regions.bin");
            if(capture || live) {
                map->GenerateSpecialTerrain();map->PrepareWaterShores();
                if(!live) {
                std::ofstream out(fixture,std::ios::binary);const auto write=[&](const auto&v){out.write(reinterpret_cast<const char*>(&v),sizeof(v));};
                write(uint32_t(0x57545232));write(uint32_t(sizeof(R250Random)));write(map->baseLevel_);write(map->genCode_);write(map->size_.workSide);write(map->random25Flag_);write(map->rng_);
                out.write(reinterpret_cast<const char*>(map->workCells_),map->size_.workSide*map->size_.workSide*sizeof(WorkCell));
                std::vector<MapCell> cells;ForCells(*map,[&](MapCell*c,int,int){cells.push_back(*c);});write(uint32_t(cells.size()));out.write(reinterpret_cast<const char*>(cells.data()),cells.size()*sizeof(MapCell));
                write(uint32_t(map->decorativeTerrain_.size()));out.write(reinterpret_cast<const char*>(map->decorativeTerrain_.data()),map->decorativeTerrain_.size());Check(static_cast<bool>(out),"old pre-region state capture succeeds");
                }
            } else {
                std::ifstream in(fixture,std::ios::binary);const auto read=[&](auto&v){in.read(reinterpret_cast<char*>(&v),sizeof(v));};
                uint32_t magic=0,rngSize=0;int side=0;read(magic);read(rngSize);read(map->baseLevel_);read(map->genCode_);read(side);read(map->random25Flag_);
                Check(magic==0x57545232 && rngSize==sizeof(R250Random) && side==map->size_.workSide,"frozen waterfall input layout matches");
                if(!in || magic!=0x57545232)return;
                read(map->rng_);in.read(reinterpret_cast<char*>(map->workCells_),side*side*sizeof(WorkCell));
                uint32_t count=0;read(count);for(uint32_t i=0;i<count;++i){MapCell c;read(c);*map->GetCellAt(c.MapCoords&0xffff,static_cast<uint32_t>(c.MapCoords)>>16)=c;}
                read(count);map->decorativeTerrain_.resize(count);in.read(reinterpret_cast<char*>(map->decorativeTerrain_.data()),count);Check(static_cast<bool>(in),"terrain, work state, RNG and protection load completely");
            }
            const auto dump=[&](const char*stage) {
                if(!capture && std::string(stage)!="water")Check(IncompleteStructuralImages(*map)==0,"all effective cliff, slope, shore, water and waterfall cells have unique complete owners at every pipeline checkpoint");
                std::ofstream out(qa/((live?"Live-":capture?"Before-":"After-")+std::to_string(seed)+"-"+stage+".txt"));
                ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
                std::printf("topology seed=%u stage=%s fingerprint=%llu open=%d\n",seed,stage,Fingerprint(*map),OpenWaterfallCliffPorts(*map));
                if(!capture && std::string(stage)!="water") {
                    const auto scene=map->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);std::ofstream(qa/((live?"Live-":"After-")+std::to_string(seed)+"-"+stage+".json"))<<audit.Json();
                    int rampErrors=0;for(const auto& issue:audit.issues)if(issue.hard && issue.code=="cliff_port")for(const auto& p:audit.pieces) {
                        const auto& shape=scene.shapes.at(p.tile);
                        if(shape.kind==MapGenConnections::Kind::Ramp && std::abs(p.x-issue.x)+std::abs(p.y-issue.y)<=7){++rampErrors;break;}
                    }
                    std::printf("RAMP COVERAGE seed=%u stage=%s hard=%d ramp=%d\n",seed,stage,audit.HardErrors(),rampErrors);
                    Check(rampErrors==0,"every live and frozen ramp vicinity has closed cliff interfaces after every pipeline stage");
                }
            };
            dump("water");map->InitRegions();map->MakeRegions();dump("regions");
            if(!capture && seed==49387281u)Check(map->AuditTerrainConnections().HardErrors()==0,"the reshaped pre-region input has no actual facade gap, overlap or height error anywhere");
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();
            map->PlanLandStructure();dump("hills");ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();dump("final");
            map->FinalTerrainAudit();Check(map->terrainAudit_.cliffPartial==0,"reported waterfall maps retain complete cliff images");
            if(!capture && !live) {
                if(seed==49074546u) {
                    for(const auto xy:{std::pair<int,int>{174,200},{175,199},{175,200}}) {
                        const auto*c=map->GetCellAt(xy.first,xy.second);const auto*f=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
                        Check(map->IsCliffFamilyTile(c)?(f && f->hasFrame && c->Level==f->heightOffset):c->Level==0,
                            "the old hole is now either real exterior ground or a complete facade at its actual TMP height");
                    }
                    Check(map->IsCliffFamilyTile(map->GetCellAt(176,188)) && map->GetCellAt(175,188)->Level==0 && map->GetCellAt(177,188)->Level==4,
                        "the moved waterfall edge separates its real lower ground from the upper beach bank");
                    const auto* beach=map->GetCellAt(178,188);
                    Check(!map->IsCliffFamilyTile(beach) && !map->IsRampArtCell(beach) && !map->IsWaterTile(beach) && beach->Level==4,
                        "the real upper bank keeps a flat cell for beach ground beside its effective shore frame");
                    for(const auto xy:{std::pair<int,int>{183,180},{190,181}})for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                        const auto*c=map->GetCellAt(xy.first+xx,xy.second+yy);const int slot=c->IsoTileTypeIndex-map->shoreTileIndex_+1;
                        if(slot!=27 && slot!=28 && slot!=31 && slot!=32)continue;
                        for(int ny=-1;ny<=1;++ny)for(int nx=-1;nx<=1;++nx) {
                            const auto*n=map->GetCellAt(xy.first+xx+nx,xy.second+yy+ny);
                            Check(!map->IsCliffFamilyTile(n) || map->CliffSubCellZ(n->IsoTileTypeIndex-map->shoreTileIndex_+1,n->Height)!=0,
                                "reported sparse back corners never sit against the low foot of another facade");
                        }
                    }
                }
                if(seed==49297968u) {
                    // This fixture freezes water before regional shape generation.
                    // Exact old facade geometry is tested by BigRampDiagonalFacade;
                    // the current full layout must validate every actual shoulder.
                    int ramps=0;ForCells(*map,[&](MapCell*c,int,int){ramps+=map->IsBigRampPiece(c);});
                    Check(ramps>0 && map->AuditTerrainConnections().HardErrors()==0,
                        "the reshaped frozen-input map preserves complete legal big ramps and every actual diagonal facade");
                }
                if(seed==49387281u)Check(map->AuditTerrainConnections().HardErrors()==0,"all actual facade endpoints and ordinary surfaces remain legal in the complete final layout");
            }
            if(!capture) {
                Check(OpenWaterfallCliffPorts(*map)==0,"both reported waterfalls retain every cliff endpoint after the full pipeline");
                if(!live && seed==44359937u) {const auto* c=map->GetCellAt(195,160);Check((std::max)({CornerHeight(c,0),CornerHeight(c,1),CornerHeight(c,2),CornerHeight(c,3)})>=4,"the repaired waterfall surface retains its upper plateau through ordinary hills");}
            }

        }
    }

    void SparseBackCornerReference()
    {
        std::set<int> observed;
        for(int theater:TestTheaters()) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,123,theater);
            for(int family:{27,31})for(int trial=0;trial<8;++trial) {
                const int ax=75+trial*2,ay=75;
                ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=0;c->Height=0;c->Level=x+y>=ax+ay+2?4:0;c->SlopeIndex=0;c->OverlayTypeIndex=-1;});
                const auto ramp=[&](int slot,int x,int y) {
                    const int tile=map->slopeSetPiecesIndex_+slot-1;const auto*a=map->TileCellAttrAt(tile,0);
                    for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                        const int sub=xx+yy*a->cellsInX;const auto*f=map->TileCellAttrAt(tile,sub);if(!f || !f->hasFrame)continue;
                        auto*c=map->GetCellAt(x+xx,y+yy);c->IsoTileTypeIndex=tile;c->Height=sub;c->Level=f->heightOffset;c->SlopeIndex=f->rampType;
                    }
                };
                if(family==27){ramp(8,ax-2,ay+2);ramp(5,ax+2,ay-2);}
                else {ramp(6,ax-3,ay-1);ramp(7,ax-2,ay+1);ramp(9,ax-1,ay-3);ramp(10,ax+1,ay-2);}
                // The two alternatives own opposite three-cell masks. Supply
                // both real surroundings instead of lifting bare low ground.
                if(trial%2==0)map->GetCellAt(ax+(family==31?1:0),ay+(family==31?1:0))->Level=4;
                const auto put=[&](int x,int y,int slot){auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=map->shoreTileIndex_+slot-1;c->Height=0;c->Level=4;};
                if(family==27){put(ax,ay+1,29);put(ax+1,ay+1,33);put(ax+1,ay,29);}
                else {put(ax,ay+1,33);put(ax,ay,29);put(ax+1,ay,33);}
                const auto random=map->RNG();map->RefineConnectedTiles(false);
                std::set<int> slots;int frames=0;
                for(int yy=0;yy<2;++yy)for(int xx=0;xx<2;++xx) {
                    const auto*c=map->GetCellAt(ax+xx,ay+yy);if(!map->IsCliffFamilyTile(c))continue;
                    const int slot=c->IsoTileTypeIndex-map->shoreTileIndex_+1;slots.insert(slot);++frames;
                    Check(map->TileCellHasFrame(c->IsoTileTypeIndex,c->Height),"diagonal back corner uses real sparse frames");
                }
                Check(slots.size()==1 && (*slots.begin()==family || *slots.begin()==family+1) && frames==3,"compatible stair corners merge into a complete diagonal back corner");
                if(slots.size()==1){const int slot=*slots.begin();observed.insert(slot);const int off=slot==27 || slot==31?1:0;
                    Check(map->GetCellAt(ax+off,ay+off)->Level==(off?4:0),"the unowned diagonal corner cell receives the correct high or low ground");}
                R250Random a=random,b=map->RNG();Check(a.Next()==b.Next(),"sparse back corner refinement preserves RNG");
            }
        }
        Check(observed==std::set<int>({27,28,31,32}),"all four diagonal back corner shapes are selected across the reference positions");
    }

    int IncompleteStructuralImages(RandomMapGenerator& map)
    {
        int bad=0;std::set<std::tuple<int,int,int,int>> seen;
        std::map<std::pair<int,int>,std::tuple<int,int,int,int>> owner;
        ForCells(map,[&](MapCell*c,int x,int y){
            const int t=c->IsoTileTypeIndex;
            bool structure=map.IsShoreTile(c) || map.IsWaterTile(c) || map.IsBigRampPiece(c)
                || (t>=map.shoreTileIndex_ && t<map.shoreTileIndex_+40);
            for(int k=0;k<4;++k)if(map.waterFamily4Base_[k]>=0 && t>=map.waterFamily4Base_[k] && t<map.waterFamily4Base_[k]+4)structure=true;
            if(!structure)return;
            const auto*a=map.TileCellAttrAt(t,0);const auto*f=map.TileCellAttrAt(t,c->Height);
            if(!a || !f || !f->hasFrame || a->cellsInX<1){++bad;return;}
            const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX,base=c->Level-f->heightOffset;
            const auto key=std::make_tuple(ax,ay,t,base);if(!seen.insert(key).second)return;
            bool complete=true;
            for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                const int sub=xx+yy*a->cellsInX;const auto*v=map.TileCellAttrAt(t,sub);if(!v || !v->hasFrame)continue;
                const auto*n=map.GetCellAt(ax+xx,ay+yy);if(!n)continue; // Shore art may be clipped outside the actual map diamond.
                const auto prior=owner.emplace(std::make_pair(ax+xx,ay+yy),key);
                if((!prior.second && prior.first->second!=key) || n->IsoTileTypeIndex!=t || n->Height!=sub || n->Level!=base+v->heightOffset)complete=false;
            }
            if(!complete){++bad;if(bad<=8)std::printf("STRUCTURAL IMAGE anchor=(%d,%d) tile=%d base=%d source=(%d,%d) sub=%d\n",ax,ay,t,base,x,y,int(c->Height));}
        });return bad;
    }

    std::vector<MapGenConnections::MicroCliffLink> EditorPorts(bool shore)
    {
        std::vector<MapGenConnections::MicroCliffLink> result(shore?43:41);
        std::set<int> loaded;
        const auto path=rampDir.parent_path().parent_path()/"ConnectedTileDrawer.ini";
        for(int i=0;i<100;++i) {
            const std::wstring section=(shore?L"Shore.":L"CliffSet.")+std::to_wstring(i);wchar_t text[256]={};
            GetPrivateProfileStringW(section.c_str(),L"TileIndices",L"",text,256,path.c_str());if(!text[0])break;
            MapGenConnections::MicroCliffLink link{};
            for(int k=0;k<2;++k) {
                const std::wstring key=L"ConnectionPoint"+std::to_wstring(k);wchar_t xy[64]={},side[24]={};
                GetPrivateProfileStringW(section.c_str(),key.c_str(),L"",xy,64,path.c_str());
                Check(swscanf_s(xy,L"%d,%d",&link.ends[k].x,&link.ends[k].y)==2,"editor connection coordinate parses");
                link.ends[k].dir=GetPrivateProfileIntW(section.c_str(),(key+L".Direction").c_str(),-2,path.c_str())/2;
                GetPrivateProfileStringW(section.c_str(),(key+L".Side").c_str(),L"Front",side,24,path.c_str());
                link.ends[k].side=std::wstring(side)==L"Back"?2:1;
            }
            std::wstring slots=text;std::replace(slots.begin(),slots.end(),L',',L' ');std::wistringstream values(slots);int index;
            while(values>>index)if(index>=0 && index+1<static_cast<int>(result.size())){result[index+1]=link;loaded.insert(index+1);}
        }
        Check(loaded.size()+1==result.size(),"the editor defines every ordinary cliff or shore slot");return result;
    }

    void ApprovedConnectionCatalogue()
    {
        using namespace MapGenConnections;
        const auto file=rampDir.parent_path().parent_path().parent_path()/"MapGenerator"/"Tests"/"Fixtures"/"approved-connections.tsv";
        for(int theater:TestTheaters()) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,123,theater);
            const auto templateScene=map->CaptureTerrainConnections();
            std::ifstream input(file);Check(static_cast<bool>(input),"approved connection golden data exists");
            std::string line;int count=0;
            while(std::getline(input,line)) {
                if(line.empty() || line[0]=='#')continue;
                std::istringstream in(line);char type;std::string id;int family,primary,target,end,ax,ay,datum,px,py,dir,side;
                Check(static_cast<bool>(in>>type>>id>>family>>primary>>target>>end>>ax>>ay>>datum>>px>>py>>dir>>side),"approved row parses");
                const auto kind=type=='R'?Kind::Ramp:Kind::Waterfall;
                const int tile=(type=='R'?map->slopeSetPiecesIndex_:map->waterFamily4Base_[family])+primary-1;
                const int targetTile=(type=='S'?map->shorePieces_:map->shoreTileIndex_)+target-1;
                const auto domain=type=='S'?Domain::Shore:Domain::Cliff;
                bool found=false;
                for(const auto& port:PortsFor(kind,primary,family))if(port.domain==domain && port.x==px && port.y==py && port.dir==dir && port.side==side && port.datum==datum)found=true;
                if(!found)std::printf("APPROVED PORT mismatch %s theater=%d\n",id.c_str(),theater);
                Check(found,"production port exactly matches the user-approved catalogue");
                const auto& shape=templateScene.shapes.at(tile);const auto& other=templateScene.shapes.at(targetTile);
                std::set<std::pair<int,int>> owned;
                for(const auto& f:shape.frames)owned.emplace(f.x,f.y);
                if(type=='R') {
                    const auto mate=RampMate(primary);
                    if(mate.slot)for(const auto& f:templateScene.shapes.at(tile+mate.slot-primary).frames)
                        owned.emplace(mate.x+f.x,mate.y+f.y);
                }
                if(domain==Domain::Cliff) {
                    bool upper=false;for(const auto& f:shape.frames)upper|=f.x==px && f.y==py && f.z==4;
                    Check(upper,"every approved ramp/waterfall cliff terminal belongs to a real upper frame");
                }
                bool overlap=false;for(const auto& f:other.frames)overlap|=owned.count({ax+f.x,ay+f.y})!=0;
                Check(!overlap,"approved connection has no real effective-cell overlap in either theater");
                const auto link=type=='S'?MicroShoreLinks(target):MicroCliffLinks(target);const auto& e=link.ends[end];
                const int dx[]={0,1,0,-1},dy[]={-1,0,1,0};
                Check(ax+e.x==px+dx[dir] && ay+e.y==py+dy[dir] && e.dir==(dir^2) && e.side==side,"approved anchors and opposite-facing endpoints agree");
                ++count;
            }
            Check(count==328,"all 80 ramp and 248 waterfall approved pairs are verified");
        }
    }

    void UnifiedConnectionConstraints()
    {
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);Prepare(*map);
        const auto sample=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Release/TerrainGeometryQA/ConnectionCheck-Roundtrip.map";
        Check(map->SaveMapFile(sample.c_str()),"the connection checker has a real IsoMapPack5 roundtrip fixture");
        {std::ofstream original(sample.parent_path()/"ConnectionCheck-Roundtrip.txt");original<<map->size_.mapWidth<<' '<<map->size_.mapHeight<<' '<<map->baseLevel_<<'\n';
        ForCells(*map,[&](MapCell*c,int x,int y){original<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
        auto scene=map->CaptureTerrainConnections();
        scene.cells.clear();for(int y=65;y<85;++y)for(int x=65;x<85;++x)scene.cells[{x,y}]={0,0,4,0,false,true};
        const auto stamp=[&](Snapshot& s,int tile,int x,int y,int datum) {
            for(const auto& f:s.shapes.at(tile).frames)s.cells[{x+f.x,y+f.y}]={tile,f.sub,datum+f.z,f.ramp,false,true};
        };
        for(const auto q:{std::tuple<int,int,int>{0,0,34},{1,0,39},{1,1,33},{0,1,40}})
            stamp(scene,map->shoreTileIndex_+std::get<2>(q)-1,74+std::get<0>(q),74+std::get<1>(q),0);
        const auto audit=MapGenConnections::Check(scene);Check(audit.Count("filler_only_loop")==4 && audit.Count("cliff_port")==0,"a port-legal filler loop is still a hard terrain defect");
        auto result=Repair(scene);Check(result.after.HardErrors()==0 && result.accepted==1,"transactional repair removes a whole filler loop without new defects");
        Check(Repair(scene).accepted==0,"constraint repair is stable when repeated");
        const int cliff=map->shoreTileIndex_,ramp=map->slopeSetPiecesIndex_;
        stamp(scene,ramp,73,73,0);Snapshot staged;
        Check(!StageReplacement(scene,{},{{73,73,cliff,0,true}},staged),"a proposed cliff is rejected before it overwrites any actual ramp frame");
        auto ownedDraft = scene;
        const std::vector<Placement> addition{{79,79,cliff,0,true}};
        const auto& frames = scene.shapes.at(cliff).frames;
        for (const auto& f : frames)
            ownedDraft.cells.at({79+f.x,79+f.y}) = {0,0,f.z,0,false,false};
        auto conflicting = addition;
        conflicting.push_back({73,73,cliff,0,true});
        Check(!StageAdditionalImages(ownedDraft,conflicting)
            && std::all_of(frames.begin(),frames.end(),[&](const Frame& f) {
                const auto& cell = ownedDraft.cells.at({79+f.x,79+f.y});
                return cell.tile == 0 && cell.sub == 0 && cell.level == f.z && cell.ramp == 0;
            }),"an invalid later image leaves the private draft unmodified");
        Check(StageReplacement(ownedDraft,{},addition,staged) && StageAdditionalImages(ownedDraft,addition)
            && std::equal(ownedDraft.cells.begin(),ownedDraft.cells.end(),staged.cells.begin(),staged.cells.end(),
                [](const auto& a,const auto& b) {
                    const auto signature = [](const auto& entry) {
                        const auto& c = entry.second;
                        return std::tie(entry.first,c.tile,c.sub,c.level,c.ramp,c.sand,c.locked);
                    };
                    return signature(a) == signature(b);
                }),"placing images in a private draft stamps the same frames as the isolated placement");
        // A shore endpoint can be reserved over an ordinary water tile.
        // The matcher must let its mate replace that water in one stamp.
        const int shore = map->shorePieces_+3;
        const auto& shoreArt = scene.shapes.at(shore);
        const Placement shoreMate{79,81,shore,0,true};
        const auto& inlet = shoreArt.ports.front();
        const auto& outlet = shoreArt.ports.back();
        constexpr int dx[]{0,1,0,-1}, dy[]{-1,0,1,0};
        const XY shoreSeat{shoreMate.x+inlet.x,shoreMate.y+inlet.y};
        const Placement fixedShore{shoreSeat.first+dx[inlet.dir]-outlet.x,
            shoreSeat.second+dy[inlet.dir]-outlet.y,shore,0,true};
        auto wetDraft = scene;
        for (const auto& f : shoreArt.frames)
            wetDraft.cells.at({shoreMate.x+f.x,shoreMate.y+f.y}) = {0,0,f.z,0};
        wetDraft.cells.at(shoreSeat) = {map->WaterFillTile(),0,0,0,true};
        wetDraft.cells.at(shoreSeat).reservedTerrainPort = true;
        auto shoreReservations = std::make_shared<TerrainReservations>();
        ReserveTerrainImage(*shoreReservations,shoreArt,fixedShore);
        wetDraft.terrainReservations = std::move(shoreReservations);
        Check(StageAdditionalImages(wetDraft,{shoreMate}),"the matching shore can replace ordinary water in a reserved socket");
        Check(!StageReplacement(wetDraft,{shoreMate},{},staged),"removing a shore mate cannot abandon its reserved socket");
        stamp(scene,cliff,73,73,0);Check(MapGenConnections::Check(scene).Count("effective_cell_overlap")>0,"surviving partial images reveal actual-cell overlap");
        const auto before=MapGenConnections::Check(scene).Json();result=Repair(scene,0,8);
        Check(result.candidates==0 && result.after.Json()==before,"zero repair budget preserves the complete input");
        Snapshot sparse;sparse.shapes=scene.shapes;
        const int corner=map->shoreTileIndex_+26;stamp(sparse,corner,74,74,0);
        sparse.cells[{75,75}]={0,0,4,0,false,false};
        Check(MapGenConnections::Check(sparse).Count("effective_cell_overlap")==0,"a sparse TMP rectangle does not claim its empty cell");
        sparse.cells[{75,75}].level=0;
        Check(MapGenConnections::Check(sparse).Count("sparse_corner_plane")==1,"sparse large corners validate their unowned plane");
        Snapshot split;split.shapes=scene.shapes;stamp(split,map->slopeSetPiecesIndex_+5,73,73,0);
        Check(MapGenConnections::Check(split).Count("ramp_assembly")==1,"a missing back-ramp half is detected");
        stamp(split,map->slopeSetPiecesIndex_+6,74,75,0);
        Check(MapGenConnections::Check(split).Count("ramp_assembly")==0,"correct assembled back-ramp halves share one datum");
        Snapshot clipped;clipped.shapes=scene.shapes;stamp(clipped,cliff,74,74,0);clipped.cells.erase({75,75});
        Check(MapGenConnections::Check(clipped).Count("incomplete_image")==0,"map-diamond clipping is not an in-bounds missing frame");
        Snapshot border;border.shapes=scene.shapes;
        stamp(border,cliff+38,74,74,0);stamp(border,cliff+7,75,74,0);
        Check(MapGenConnections::Check(border).Count("cliff_port")==1,"a border cap with no open ports of its own can still block its neighbour");
        const auto borderSize=border.cells.size();const auto fixedBorder=Repair(border);
        Check(fixedBorder.after.HardErrors()==0 && border.cells.size()==borderSize,
            "repair replaces the wrong neighbouring cap with a border-clipped front wall without inventing outside cells");
        Check(!StageReplacement(border,{},{{-2000,-2000,cliff+7,0,true}},staged),"an image entirely outside the map has no legal placement");        Snapshot water;water.shapes=scene.shapes;
        for(int y=70;y<80;++y)for(int x=70;x<80;++x)water.cells[{x,y}]={0,0,0,0,false,false};
        stamp(water,map->waterTileIndex_+2,74,74,0);water.cells[{74,74}]={0,0,0,0,false,false};
        Check(MapGenConnections::Check(water).Count("incomplete_image")>0,"a partially replaced ordinary water image is detected");
        const auto repairedWater=Repair(water);
        Check(repairedWater.after.HardErrors()==0 && repairedWater.accepted==1,"surviving ordinary water cells become complete random single-cell variants");
        stamp(water,map->waterTileIndex_+6,74,74,0);water.cells[{74,74}]={0,0,0,0,false,false};
        const auto reefBefore=MapGenConnections::Check(water).Json();
        Check(Repair(water).after.Json()==reefBefore,"partial reef art is reported and preserved rather than erased by a repair");
        Snapshot ports;
        for(int y=-2;y<=2;++y)for(int x=-2;x<=2;++x)ports.cells[{x,y}]={0,0,0,0,false,false};
        Shape first;first.tile=100;first.width=first.height=1;first.kind=Kind::Cliff;
        first.frames={{0,0,0,0,0,0}};first.ports={{0,0,0,1,0,Domain::Cliff}};
        Shape second=first;second.tile=101;second.ports={{0,0,2,1,0,Domain::Shore}};
        ports.shapes[100]=first;ports.shapes[101]=second;stamp(ports,100,0,0,0);stamp(ports,101,0,-1,0);
        Check(MapGenConnections::Check(ports).matchedPorts==0,"coincident cliff and shore interfaces do not match across domains");
        ports.shapes[101].ports[0].domain=Domain::Cliff;
        Check(MapGenConnections::Check(ports).matchedPorts==2,"opposite same-domain ports at the same datum match in both directions");
        ports.cells[{0,-1}].level=4;
        Check(MapGenConnections::Check(ports).matchedPorts==0,"identical geometry at different datums does not match");
        auto broken=ports;broken.cells[{0,0}].level=8;
        Check(!ClosesChangedImages(ports,broken,MapGenConnections::Check(broken)),"a changed image with a remaining open endpoint cannot pass a repair transaction");
        ports.cells[{0,-1}].level=0;ports.shapes[101].ports[0].side=2;
        Check(MapGenConnections::Check(ports).matchedPorts==0,"front and back interfaces cannot be interchanged");
        Snapshot bare;bare.cells[{0,0}]={0,0,4,0,false,false};bare.cells[{1,0}]={0,0,8,0,false,false};
        Check(MapGenConnections::Check(bare).Count("unpainted_height_edge")==1,"unpainted four-level ground steps are detected independently of tile endpoints");
        bare.cells[{1,0}].ramp=1;Check(MapGenConnections::Check(bare).Count("unpainted_height_edge")==0,"ordinary slope neighbours are evaluated through their slope geometry");
        Snapshot crest;crest.shapes=scene.shapes;
        stamp(crest,cliff+20,74,74,0); // C21 owns the north and east faces.
        stamp(crest,cliff+3,73,75,0);  // C4 owns the west and south faces.
        crest.cells[{74,75}]={0,0,0,0,false,false};
        const auto crestAudit=MapGenConnections::Check(crest);
        Check(std::any_of(crestAudit.issues.begin(),crestAudit.issues.end(),[](const Issue& issue) {
            return issue.code=="cliff_ground_plane" && issue.hard && issue.x==74 && issue.y==75
                && issue.expected==4 && issue.actual==0;
        }),"two complete cliff images enclosing a low cell on their crest report the missing upper plane");
        crest.cells.at({74,75}).level=4;
        Check(MapGenConnections::Check(crest).Count("cliff_ground_plane")==0,"a correctly filled crest passes the plane check");
        crest.cells.at({74,75}).level=0;
        crest.cells.erase({74,76});
        Check(MapGenConnections::Check(crest).Count("cliff_ground_plane")==0,"an incomplete wall cannot prove a closed crest");
        Snapshot route;route.cells[ {0,0} ]={0,0,0,0,false,false};
        route.cells[{1,0}]={500,0,0,1,false,false};route.cells[{2,0}]={0,0,1,0,false,false};route.cells[{3,0}]={0,0,1,0,false,false};
        auto blocked=route;blocked.shapes[100]=first;blocked.cells[{1,0}]={100,0,0,0,false,false};
        std::optional<XY> lostUpper;
        Check(!PreservesLandAccess(route,blocked,&lostUpper) && lostUpper == XY{2,0},
            "a blocked ramp reports the first unchanged upper cell that loses access");
        Check(StillLosesUpperGround(route,Crop(blocked,1,0,1,0),{2,0}),
            "a ramp edit can still cut off the same upper cell outside the draft");
        Check(!StillLosesUpperGround(route,Crop(route,1,0,1,0),{2,0}),
            "a restored ramp can reach base ground outside the draft");
        Check(PreservesLandAccess(blocked,route),"restoring an old blocked route is allowed");
        const auto upperGround = ReachableUpperGround(route);
        Check(upperGround == std::set<XY>{{2,0},{3,0}}, "baseline access retains reachable flat upper cells");
        Check(StartingCrestsWithDescent(route,{}).empty(),"one level is insufficient for a cliff starting descent");
        Snapshot starts;
        starts.cells[{0,0}]={};
        for (int i=1;i<=4;++i) starts.cells[{i,0}]={500,0,i-1,1};
        starts.cells[{5,0}]={0,0,4};
        starts.cells[{7,0}]={0,0,8};
        Check(StartingCrestsWithDescent(starts,{}) == std::set<XY>{{5,0}},
            "starting plots can use a full real descent and skip an isolated shelf");
        Check(StartingCrestsWithDescent(starts,{{3,0}}).empty(),
            "a blocked grade cannot qualify a high starting plot");
        Check(!PreservesLocalLandAccess(route,blocked,upperGround,{0,-1,4,1}),
              "a fully enclosed local draft detects the cut ramp");
        Check(PreservesLocalLandAccess(route,blocked,upperGround,{0,-1,3,1}),
              "a local draft still permits a possible exit through its edge");
        Check(!OnlyAddsLand(route,blocked) && OnlyAddsLand(blocked,route),"the monotonic fast path only accepts additions without removing an old walkable surface");
        auto rockRoute=route;Shape rampRock;rampRock.tile=500;rampRock.kind=Kind::Ramp;rampRock.width=rampRock.height=1;rampRock.frames={{0,0,0,0,1,15}};rockRoute.shapes[500]=rampRock;
        Check(OnlyAddsLand(rockRoute,blocked) && PreservesLandAccess(rockRoute,blocked),"a rock subframe in the ramp family never creates a fictitious old walking route");
        auto walkRoute=rockRoute;walkRoute.shapes[500].frames[0].terrain=0;
        Check(!OnlyAddsLand(walkRoute,blocked) && !PreservesLandAccess(walkRoute,blocked),"a real walkable ramp subframe retains its route protection");
        auto contact=bare;contact.cells[{1,0}].tile=500;contact.cells[{1,0}].ramp=0;contact.shapes[500]=rampRock;contact.shapes[500].frames[0].ramp=0;
        Check(MapGenConnections::Check(contact).Count("unpainted_height_edge")==0,"a rock cap is not a flat walking surface");
        contact.shapes[500].frames[0].terrain=0;
        Check(MapGenConnections::Check(contact).Count("unpainted_height_edge")==1,"flat walkable ramp cells participate in the height-edge constraint");        auto immutable=route;immutable.cells[{1,0}].locked=true;auto repainted=immutable;repainted.cells[{1,0}].tile=501;
        Check(!PreservesHardConstraints(immutable,repainted,MapGenConnections::Check(immutable),MapGenConnections::Check(repainted)),"a protected cell cannot be repainted even when its shape and route stay equivalent");        auto shifted=route;for(const auto& entry:route.cells)shifted.cells[{entry.first.first-10,entry.first.second-5}]=entry.second;
        for(const auto& entry:route.cells)shifted.cells.erase(entry.first);
        auto shiftedBlocked=shifted;shiftedBlocked.shapes[100]=first;shiftedBlocked.cells[{-9,-5}]={100,0,0,0,false,false};
        Check(!PreservesLandAccess(shifted,shiftedBlocked),"dense access validation handles negative coordinates and shared slope edges");
        auto distant=route;distant.cells[{1000000,1000000}]={0,0,0,0,false,false};auto distantBlocked=blocked;distantBlocked.cells[{1000000,1000000}]={0,0,0,0,false,false};
        Check(!PreservesLandAccess(distant,distantBlocked),"sparse coordinates retain the unbounded access check");
        auto heightBlocked=route;heightBlocked.cells[{1,0}].ramp=0;
        Check(!PreservesLandAccess(route,heightBlocked),"changing a slope profile cannot hide loss of an unchanged upper route");
        Check(!PreservesPreparedLandAccess(route,heightBlocked,upperGround,&lostUpper)
            && lostUpper && upperGround.count(*lostUpper),
            "a prepared access proof finds a lost upper cell even beyond the edited ramp");
        auto alternateApproach=route;
        for (const auto& [at,cell] : route.cells) alternateApproach.cells[{at.first,at.second+1}]=cell;
        auto oneApproachClosed=alternateApproach;
        oneApproachClosed.cells[{1,0}].ramp=0;
        Check(PreservesPreparedLandAccess(alternateApproach,oneApproachClosed,
            ReachableUpperGround(alternateApproach),&lostUpper) && !lostUpper,
            "a retained upper route can reconnect through another slope outside the edited cells");
        auto* slope=map->GetCellAt(75,75);const auto oldSlope=*slope;
        slope->IsoTileTypeIndex=map->rampBaseIndex_+7;slope->Height=0;slope->Level=4;slope->SlopeIndex=8;
        Check(map->RampSharesPlane(74,76,4,1,-1) && !map->RampSharesPlane(74,76,5,1,-1),
            "diagonal ramp clearance compares the actual shared low vertex rather than its remote highest vertex");
        *slope=oldSlope;
    }

    void EditorConnectionRules()
    {
        for(bool shore:{false,true}) {
            const auto expected=EditorPorts(shore);
            for(size_t slot=1;slot<expected.size();++slot) {
                const auto actual=shore?MapGenConnections::MicroShoreLinks(static_cast<int>(slot)):MapGenConnections::MicroCliffLinks(static_cast<int>(slot));
                for(const auto&e:expected[slot].ends) {
                    bool found=false;for(const auto&f:actual.ends)found|=e.x==f.x && e.y==f.y && e.dir==f.dir && e.side==f.side;
                    Check(found,"generator endpoints match the editor INI in coordinate, facing and front/back side");
                }
            }
        }
    }

    int LocalCliffOpenPorts(RandomMapGenerator& map,int cx,int cy,int radius)
    {
        const auto reference=EditorPorts(false);using Key=std::tuple<int,int,int,int,int>;
        std::set<Key> ports,terminals;std::set<std::tuple<int,int,int>> anchors;
        const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
        ForCells(map,[&](MapCell*c,int x,int y){
            const int slot=c->IsoTileTypeIndex-map.shoreTileIndex_+1;
            if(slot<1 || slot>40)return;
            const auto*a=map.TileCellAttrAt(c->IsoTileTypeIndex,0);const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX;
            if(!anchors.emplace(ax,ay,c->IsoTileTypeIndex).second)return;
            const int base=c->Level-map.CliffSubCellZ(slot,c->Height);
            for(const auto&e:reference[slot].ends)ports.emplace(ax+e.x,ay+e.y,e.dir,e.side,base);
        });
        anchors.clear();
        ForCells(map,[&](MapCell*c,int x,int y){
            if(!map.IsBigRampPiece(c))return;
            const auto*a=map.TileCellAttrAt(c->IsoTileTypeIndex,0);const auto*f=map.TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            const int ax=x-c->Height%a->cellsInX,ay=y-c->Height/a->cellsInX;
            if(!anchors.emplace(ax,ay,c->IsoTileTypeIndex).second)return;
            const auto e=MapGenConnections::MicroRampEnd(c->IsoTileTypeIndex-map.slopeSetPiecesIndex_+1);
            if(e.dir>=0)terminals.emplace(ax+e.x,ay+e.y,e.dir,e.side,c->Level-f->heightOffset);
        });
        int result=0;
        for(const auto&p:ports) {
            const int x=std::get<0>(p),y=std::get<1>(p),d=std::get<2>(p);
            if(std::abs(x-cx)+std::abs(y-cy)>radius)continue;
            const Key other{x+dx[d],y+dy[d],d^2,std::get<3>(p),std::get<4>(p)};
            if(!ports.count(other) && !terminals.count(other))++result;
        }
        return result;
    }

    void RampLatencyReplay(bool live,uint32_t seed=32241671u)
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto qa=root/"MapGenerator/Release/RampLatencyFeedback"/(seed==32241671u?"":std::to_string(seed));std::filesystem::create_directories(qa);
        const int reportedX=seed==32241671u?66:195,reportedY=seed==32241671u?86:173;
        const bool capture=std::getenv("RMG_LATENCY_CAPTURE")!=nullptr,benchmark=std::getenv("RMG_LATENCY_BENCHMARK")!=nullptr;
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
        auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"ramp latency UI feedback initializes");LoadRampAttrs(*map);
        if(!capture && !benchmark && !live) {
            auto original=map->CaptureTerrainConnections();
            std::ifstream failed(root/("MapGenerator/Tests/Fixtures/"+std::to_string(seed)+"-ramp-final.txt"));
            int w=0,h=0,base=0;failed>>w>>h>>base;original.baseLevel=base;
            Check(w==100 && h==150,"the original latency feedback final map is retained");
            int x,y,t,sub,z,ramp;while(failed>>x>>y>>t>>sub>>z>>ramp)original.cells[{x,y}]={t,sub,z,ramp,false,false};
            const auto audit=MapGenConnections::Check(original);int nearby=0;
            for(const auto& i:audit.issues)if(i.hard && std::abs(i.x-reportedX)+std::abs(i.y-reportedY)<=8)++nearby;
            Check(nearby>=(seed==32241671u?4:1),"the frozen original final map reproduces the reported blocked ramp terminal");
        }
        uint64_t elapsed=0;const auto measure=[&](const char* stage,auto run){const auto t=GetTickCount64();run();const auto ms=GetTickCount64()-t;elapsed+=ms;std::printf("SEED-PROFILE seed=%u live=%d stage=%s ms=%llu\n",seed,live?1:0,stage,ms);};
        const auto fixture=root/("MapGenerator/Tests/Fixtures/"+std::to_string(seed)+"-ramp-regions.bin");
        if(capture || live) {
            measure("water",[&]{map->GenerateSpecialTerrain();map->PrepareWaterShores();});
            if(capture) {
                Check(!std::filesystem::exists(fixture),"ramp performance capture does not overwrite the original input");if(std::filesystem::exists(fixture))return;
                std::ofstream out(fixture,std::ios::binary);const auto write=[&](const auto&v){out.write(reinterpret_cast<const char*>(&v),sizeof(v));};
                write(uint32_t(0x57545232));write(uint32_t(sizeof(R250Random)));write(map->baseLevel_);write(map->genCode_);write(map->size_.workSide);write(map->random25Flag_);write(map->rng_);
                out.write(reinterpret_cast<const char*>(map->workCells_),map->size_.workSide*map->size_.workSide*sizeof(WorkCell));
                std::vector<MapCell> cells;ForCells(*map,[&](MapCell*c,int,int){cells.push_back(*c);});write(uint32_t(cells.size()));out.write(reinterpret_cast<const char*>(cells.data()),cells.size()*sizeof(MapCell));
                write(uint32_t(map->decorativeTerrain_.size()));out.write(reinterpret_cast<const char*>(map->decorativeTerrain_.data()),map->decorativeTerrain_.size());Check(static_cast<bool>(out),"ramp latency original terrain, work and random state are frozen");
            }
        } else {
            std::ifstream in(fixture,std::ios::binary);const auto read=[&](auto&v){in.read(reinterpret_cast<char*>(&v),sizeof(v));};uint32_t magic=0,rngSize=0;int side=0;
            read(magic);read(rngSize);read(map->baseLevel_);read(map->genCode_);read(side);read(map->random25Flag_);
            Check(magic==0x57545232 && rngSize==sizeof(R250Random) && side==map->size_.workSide,"ramp latency frozen input layout matches");if(!in || magic!=0x57545232)return;
            read(map->rng_);in.read(reinterpret_cast<char*>(map->workCells_),side*side*sizeof(WorkCell));uint32_t count=0;read(count);
            for(uint32_t i=0;i<count;++i){MapCell c;read(c);*map->GetCellAt(c.MapCoords&0xffff,static_cast<uint32_t>(c.MapCoords)>>16)=c;}
            read(count);map->decorativeTerrain_.resize(count);in.read(reinterpret_cast<char*>(map->decorativeTerrain_.data()),count);Check(static_cast<bool>(in),"ramp latency complete frozen input loads");
        }
        const auto dump=[&](const char*stage) {
            const auto name=std::string(capture?"Before-":live?"Live-":"After-")+stage;
            std::ofstream out(qa/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
            const auto audit=map->AuditTerrainConnections();std::ofstream(qa/(name+".json"))<<audit.Json();
            int nearby=0;for(const auto&i:audit.issues)if(i.hard && std::abs(i.x-reportedX)+std::abs(i.y-reportedY)<=8)++nearby;
            std::printf("RAMP-LATENCY stage=%s hard=%d nearby=%d\n",stage,audit.HardErrors(),nearby);
            if(!capture && !benchmark) {Check(nearby==0,"every connection and height constraint closes around the reported ramp");Check(IncompleteStructuralImages(*map)==0,"the latency seed keeps every real ramp and cliff frame complete");if(std::string(stage)=="final")Check(audit.HardErrors()==0,"the complete fixed latency map passes every hard terrain constraint");}
        };
        measure("regions",[&]{map->InitRegions();map->MakeRegions();});dump("regions");
        measure("objects",[&]{map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();});dump("pre-hills");
        measure("hills",[&]{map->PlanLandStructure();});dump("hills");
        measure("final",[&]{ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();});dump("final");
        std::printf("SEED-PROFILE seed=%u live=%d total-ms=%llu checks=%s\n",seed,live?1:0,elapsed,capture||benchmark?"capture-only":"enabled");
    }

    void WriteConnectionState(RandomMapGenerator& map,const std::filesystem::path& file)
    {
        const auto scene=map.CaptureTerrainConnections();std::ofstream out(file);
        out<<map.size_.mapWidth<<' '<<map.size_.mapHeight<<' '<<map.baseLevel_<<'\n';
        for(const auto& entry:scene.cells) {
            const auto& c=entry.second;const auto& xy=entry.first;
            const int mark=xy.first+map.size_.workSide*xy.second;
            out<<xy.first<<' '<<xy.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<' '<<c.locked<<' '
                <<(map.decorativeTerrain_.empty()?0:int(map.decorativeTerrain_[mark]))<<' '<<c.overlay<<' '<<c.overlayData<<'\n';
        }
        Check(static_cast<bool>(out),"the complete failed terrain layout and ownership locks are saved");
    }

    std::set<MapGenConnections::XY> ProtectedShoreFragmentFrames(const MapGenConnections::Snapshot& scene,const MapGenConnections::Audit& audit)
    {
        std::set<MapGenConnections::XY> result;
        for(const auto& p:audit.pieces) {
            const auto& s=scene.shapes.at(p.tile);if(p.complete || s.kind!=MapGenConnections::Kind::Shore)continue;
            bool locked=false;
            for(const auto& f:s.frames){const auto c=scene.cells.find({p.x+f.x,p.y+f.y});if(c!=scene.cells.end() && c->second.tile==p.tile && c->second.sub==f.sub)locked|=c->second.locked;}
            if(locked)for(const auto& f:s.frames)result.emplace(p.x+f.x,p.y+f.y);
        }
        return result;
    }

    int ReplayConnectionState(RandomMapGenerator& map,const std::filesystem::path& file,bool respectLocks=true,bool auditOnly=false)
    {
        std::ifstream in(file);int width=0,height=0,base=0;in>>width>>height>>base;
        Check(width==map.size_.mapWidth && height==map.size_.mapHeight,"a saved whole-map failure retains its exact dimensions");
        map.baseLevel_=base;map.terrainObjects_.clear();map.decorativeTerrain_.assign(static_cast<size_t>(map.size_.workSide)*map.size_.workSide,0);
        int x,y,t,sub,z,ramp,locked,mark;std::string line;std::getline(in,line);
        while(std::getline(in,line)) {
            if(line.empty())continue;std::istringstream row(line);int overlay=-2,overlayData=0;
            Check(static_cast<bool>(row>>x>>y>>t>>sub>>z>>ramp>>locked>>mark),"frozen terrain row retains all required fields");
            row>>overlay>>overlayData;
            auto* c=map.GetCellAt(x,y);Check(c!=nullptr,"every frozen layout cell remains inside the actual map");if(!c)continue;
            c->IsoTileTypeIndex=t;c->Height=sub;c->Level=z;c->SlopeIndex=ramp;c->OverlayTypeIndex=overlay>=-1?overlay:locked && respectLocks?1:-1;c->OverlayData=static_cast<uint8_t>(overlayData);c->AltFlags=0;
            // Snapshots retain object/foundation locks without object names.
            // Restore those coordinates as protection markers for both the
            // native transaction gate and the legacy refinement preflight.
            if(locked && respectLocks && c->OverlayTypeIndex<0 && !map.IsDirtRoadTile(c))
                map.terrainObjects_.emplace_back(CellStruct{static_cast<int16_t>(x),static_cast<int16_t>(y)},"QA_LOCK");
            map.decorativeTerrain_[x+map.size_.workSide*y]=static_cast<uint8_t>(mark);
        }
        Check(in.eof(),"the exact frozen placed terrain loads completely");
        const auto original=map.CaptureTerrainConnections();const auto before=MapGenConnections::Check(original);
        if(auditOnly) {
            // Historical output is an immutable negative control for the
            // checker. Fresh generation below must pass on the entire map;
            // it is never assessed only at these historical coordinates.
            const auto name=file.filename().string();std::vector<std::tuple<std::string,int,int>> expected;
            if(name=="38347937-water-sand.state")expected={{"shore_sand_in_water",66,23},{"shore_sand_in_water",70,23},{"shore_sand_in_water",81,14}};
            if(name=="3637062-shore-land.state")expected={{"shore_land_side",37,88},{"shore_land_side",38,88}};
            if(name.find("1931094269-")==0)expected={{"cliff_port",15,93},{"cliff_port",117,39}};
            if(name.find("1987788208-")==0)expected={{"unpainted_height_edge",109,137},{"cliff_port",109,139},{"cliff_port",110,136}};
            if(name.find("658850213-")==0)expected={{"unpainted_height_edge",45,107},{"cliff_port",46,106},{"cliff_port",46,109},{"shore_port",204,192}};
            for(const auto& item:expected) {
                const bool found=std::any_of(before.issues.begin(),before.issues.end(),[&](const MapGenConnections::Issue& issue){return issue.hard && issue.code==std::get<0>(item) && issue.x==std::get<1>(item) && issue.y==std::get<2>(item);});
                Check(found,"the independent frozen negative control still rejects each original defect");
            }
            std::printf("QA-NEGATIVE %s hard=%d expected-defects=%zu\n",name.c_str(),before.HardErrors(),expected.size());
            return before.HardErrors();
        }
        for(int attempt=0;attempt<3 && map.AuditTerrainConnections().HardErrors();++attempt) {
            map.RepairTerrainConnections(512,16);
            if(!map.AuditTerrainConnections().HardErrors())break;
            if(!ProtectedShoreFragmentFrames(original,before).empty())break;
            map.connectionRefineValid_[0]=map.connectionRefineValid_[1]=false;
            map.RefineConnectedTiles(false);map.RepairWaterfallCliffSides();map.RefineConnectedTiles(true);map.EnsureShoreBeach();map.RepairTerrainConnections(512,16);
        }
        const auto after=map.CaptureTerrainConnections();const auto audit=MapGenConnections::Check(after);
        std::printf("QA-FROZEN %s hard=%d -> %d\n",file.filename().string().c_str(),before.HardErrors(),audit.HardErrors());
        if(audit.HardErrors()) {
            const auto output=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Release/ShoreFeedback3637062/Debug";
            std::filesystem::create_directories(output);std::ofstream(output/(file.stem().string()+"-after.json"))<<audit.Json();
            WriteConnectionState(map,output/(file.stem().string()+"-after.state"));
            for(const auto& issue:audit.issues)if(issue.hard)std::printf("QA-FROZEN-ISSUE %s (%d,%d) tile=%d\n",issue.code.c_str(),issue.x,issue.y,issue.tile);
        }

        Check(MapGenConnections::PreservesHardConstraints(original,after,before,audit),"whole-map repair preserves every ownership, connection and height constraint");
        for(const auto& entry:original.cells)if(entry.second.locked) {
            const auto& a=entry.second;const auto& b=after.cells.at(entry.first);
            Check(std::tie(a.tile,a.sub,a.level,a.ramp)==std::tie(b.tile,b.sub,b.level,b.ramp),"frozen repair preserves every original protected terrain cell");
        }
        return audit.HardErrors();
    }

    void ReplayStateDiagnostic()
    {
        wchar_t name[32768]={};const bool supplied=GetEnvironmentVariableW(L"RMG_REPLAY_STATE",name,32768)>0;Check(supplied,"a frozen state file is supplied");if(!supplied)return;
        const auto file=std::filesystem::path(name);std::ifstream header(file);int width=0,height=0,base=0;header>>width>>height>>base;
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,60);cfg.overrideMapWidth=width;cfg.overrideMapHeight=height;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"independent saved-state replay initializes");LoadRampAttrs(*map);
        Check(ReplayConnectionState(*map,file,std::getenv("RMG_REPLAY_WITHOUT_LOCKS")==nullptr)==0,"saved-state diagnostic closes every hard constraint");
    }
    void AutonomousTerrainSweep(int batch)
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();const auto output=root/"MapGenerator/Release/AutonomousTerrainQA";
        const auto fixtures=root/"MapGenerator/Tests/Fixtures/AutonomousTerrainQA";
        std::filesystem::create_directories(output);std::filesystem::create_directories(fixtures);
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        for(int sample=0;sample<4;++sample) {
            const int index=batch*4+sample;const uint32_t seed=mix(0x63D83595u+0xA511E9B3u*static_cast<uint32_t>(index+1));
            const int width=index%2?100:80,height=index%2?150:80;
            const auto name=std::to_string(seed)+"-"+std::to_string(width)+"x"+std::to_string(height);
            const auto saved=fixtures/(name+".state");
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.overrideMapWidth=width;cfg.overrideMapHeight=height;cfg.landType=RmLandType::Inland;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"autonomous UI seed and settings initialize");LoadRampAttrs(*map);
            const auto started=GetTickCount64();map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();
            const int regionIncomplete=IncompleteStructuralImages(*map);
            if(regionIncomplete && !std::filesystem::exists(fixtures/(name+"-regions.state")))WriteConnectionState(*map,fixtures/(name+"-regions.state"));
            Check(regionIncomplete==0,"all generated structural images have unique complete owners after region placement");
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();
            const int hillsIncomplete=IncompleteStructuralImages(*map);
            if(hillsIncomplete && !std::filesystem::exists(fixtures/(name+"-hills.state")))WriteConnectionState(*map,fixtures/(name+"-hills.state"));
            Check(hillsIncomplete==0,"hill and micro generation preserve every effective structural frame");
            ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            const auto elapsed=GetTickCount64()-started;const auto scene=map->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);
            std::ofstream(output/(name+".json"))<<audit.Json();
            {std::ofstream out(output/(name+".txt"));for(const auto& entry:scene.cells){const auto& c=entry.second;out<<entry.first.first<<' '<<entry.first.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<'\n';}}
            int objectsInWater=0;for(const auto& obj:map->terrainObjects_){const auto* c=map->GetCellAt(obj.coords.X,obj.coords.Y);if(c && map->IsWaterTile(c))++objectsInWater;}
            std::printf("QA-SEED index=%d seed=%u size=%dx%d ms=%llu hard=%d overlap=%d filler=%d objects-in-water=%d\n",index,seed,width,height,elapsed,audit.HardErrors(),audit.Count("effective_cell_overlap"),audit.Count("filler_only_loop"),objectsInWater);
            if(audit.HardErrors() && !std::filesystem::exists(saved))WriteConnectionState(*map,saved);
            for(const auto& i:audit.issues)if(i.hard)std::printf("QA-ISSUE seed=%u code=%s x=%d y=%d tile=%d\n",seed,i.code.c_str(),i.x,i.y,i.tile);
            Check(audit.HardErrors()==0,"every complete automatically sampled map passes all hard terrain constraints");
            Check(IncompleteStructuralImages(*map)==0 && objectsInWater==0,"the final map retains complete images and no terrain objects in water");
            for(const auto& snapshot:{saved,fixtures/(name+"-regions.state"),fixtures/(name+"-hills.state")}) {
                if(!std::filesystem::exists(snapshot))continue;
                auto frozen=std::make_unique<RandomMapGenerator>();frozen->SetSettings(settings);LoadTheaterFixture(*frozen,0);Check(frozen->GenerateMapBody(cfg),"frozen whole-map replay initializes");LoadRampAttrs(*frozen);const int rejected=ReplayConnectionState(*frozen,snapshot,true,true);Check(rejected>0,"the whole-map checker rejects the immutable historical failing output");
                const auto lockedFrames=ProtectedShoreFragmentFrames(frozen->CaptureTerrainConnections(),frozen->AuditTerrainConnections());
                const int remaining=ReplayConnectionState(*frozen,snapshot);
                if(remaining && !lockedFrames.empty()) {
                    const auto blocked=frozen->AuditTerrainConnections();bool expected=remaining<=rejected;
                    for(const auto& i:blocked.issues)if(i.hard)expected&=lockedFrames.count({i.x,i.y})!=0 && (i.code=="incomplete_image" || i.code=="effective_cell_overlap" || i.code=="shore_port");
                    Check(expected,"only the original object-locked damaged shore may remain rejected; unrelated hard errors must repair");
                    std::printf("QA-PROTECTED-REJECTION %s hard=%d\n",snapshot.filename().string().c_str(),remaining);continue;
                }
                Check(remaining==0,"the same frozen placed layout repairs without changing any protected object cell");
                Check(IncompleteStructuralImages(*frozen)==0,"the repaired frozen stage retains complete structural images");
                const auto fixed=frozen->CaptureTerrainConnections();std::ofstream out(output/(snapshot.stem().string()+"-frozen-after.txt"));for(const auto& entry:fixed.cells){const auto& c=entry.second;out<<entry.first.first<<' '<<entry.first.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<'\n';}
            }
        }
    }




    void ShoreLandSideFeedback()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto output=root/"MapGenerator/Release/ShoreFeedback3637062";
        const auto fixture=root/"MapGenerator/Tests/Fixtures/3637062-shore-land.state";
        auto frozen=std::make_unique<RandomMapGenerator>();auto cfg=Config(123,0,100,50);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*frozen,0);Check(frozen->GenerateMapBody(cfg),"frozen dry-shore counterexample initializes");LoadRampAttrs(*frozen);
        Check(ReplayConnectionState(*frozen,fixture,true,true)==2,"the full-map checker rejects both wrongly wet land-side cells in the exact historical output");
        const auto before=frozen->CaptureTerrainConnections();const auto oldAudit=MapGenConnections::Check(before);
        Check(oldAudit.Count("shore_land_side")==2,"the original defects are shoreline surface errors even though every port matches");
        frozen->RepairTerrainConnections(64,8,MapGenConnections::RepairScope::Shores);
        const auto after=frozen->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(after);
        Check(audit.HardErrors()==0,"the frozen complete map repairs every hard constraint without moving the shore artwork");
        Check(MapGenConnections::PreservesHardConstraints(before,after,oldAudit,audit),"dry-shore fill preserves all original locks and existing valid structure");
        for(const auto& entry:before.cells) {
            const auto& a=entry.second;const auto& b=after.cells.at(entry.first);
            if((entry.first.first==37 || entry.first.first==38) && entry.first.second==88) {
                const auto* c=frozen->GetCellAt(entry.first.first,entry.first.second);
                Check(!frozen->IsWaterTile(c) && frozen->IsGreenGroundTile(c),"the two reported sea cells become proper dry shoreline sand");
            } else Check(std::tie(a.tile,a.sub,a.level,a.ramp)==std::tie(b.tile,b.sub,b.level,b.ramp),"every unreported placed terrain cell is unchanged in the exact frozen repair");
        }
        frozen->EnsureShoreBeach();const auto beachFinal=frozen->CaptureTerrainConnections();
        Check(MapGenConnections::PreservesHardConstraints(before,beachFinal,oldAudit,MapGenConnections::Check(beachFinal)) && MapGenConnections::Check(beachFinal).HardErrors()==0,"shore sand LAT completion preserves every locked cell and complete image");
        {std::ofstream out(output/"Fixed-frozen.txt");for(const auto& e:beachFinal.cells){const auto& c=e.second;out<<e.first.first<<' '<<e.first.second<<' '<<c.tile<<' '<<c.sub<<' '<<c.level<<' '<<c.ramp<<'\n';}}
        auto locked=before;locked.cells.at({37,88}).locked=locked.cells.at({38,88}).locked=true;
        Check(MapGenConnections::FillShoreLandSides(locked)==0,"protected offending water cells are never silently overwritten");
        for(const auto& e:before.cells){const auto& b=locked.cells.at(e.first);Check(std::tie(e.second.tile,e.second.sub,e.second.level,e.second.ramp)==std::tie(b.tile,b.sub,b.level,b.ramp),"a refused locked fill changes no terrain data");}
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        for(int vegetation:{100,50}) {
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();settings.VegetationMinimums.assign(5,vegetation);settings.VegetationMaximums.assign(5,vegetation);settings.MinTiberium=settings.MaxTiberium=1375;map->SetSettings(settings);
            auto fresh=Config(mix(3637062u^0xB7E15162u),0,100,50);fresh.global=map->RollGlobalOptions(mix(3637062u^0x243F6A88u));fresh.randomSeed=fresh.global.seed04C;
            fresh.global.cliffDensity=100;fresh.global.waterAmount=fresh.waterAmount=50;fresh.connectivity=56;fresh.oreDensity=1;fresh.landType=RmLandType::Inland;fresh.overrideMapWidth=100;fresh.overrideMapHeight=150;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(fresh),"reported UI settings regenerate");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();
            Check(map->AuditTerrainConnections().HardErrors()==0,"whole region stage closes both shore ports and land-side surfaces");
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();
            const auto final=map->AuditTerrainConnections();std::ofstream(output/("Fixed-v"+std::to_string(vegetation)+".json"))<<final.Json();
            {std::ofstream out(output/("Fixed-v"+std::to_string(vegetation)+".txt"));ForCells(*map,[&](MapCell* c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
            Check(final.HardErrors()==0 && IncompleteStructuralImages(*map)==0,"fresh final map passes the strengthened complete-map checker");
            if(final.HardErrors())WriteConnectionState(*map,output/("Fresh-v"+std::to_string(vegetation)+".state"));
            std::printf("SHORE-LAND seed=3637062 vegetation=%d final=%d target-water=%d/%d\n",vegetation,final.HardErrors(),map->IsWaterTile(map->GetCellAt(37,88)),map->IsWaterTile(map->GetCellAt(38,88)));
        }
    }

    void ShoreLAT38347937()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto output=root/"MapGenerator/Release/ShoreFeedback38347937";
        std::filesystem::create_directories(output);
        const bool capture=std::getenv("RMG_CAPTURE_SHORE38347937")!=nullptr;
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
        settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
        auto cfg=Config(mix(38347937u^0xB7E15162u),0,100,100);cfg.global=map->RollGlobalOptions(mix(38347937u^0x243F6A88u));
        cfg.randomSeed=cfg.global.seed04C;cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=100;cfg.connectivity=56;
        cfg.landType=RmLandType::Inland;cfg.overrideMapWidth=cfg.overrideMapHeight=80;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"reported water LAT input initializes");LoadRampAttrs(*map);
        if(!capture) {
            auto frozen=std::make_unique<RandomMapGenerator>();frozen->SetSettings(settings);LoadTheaterFixture(*frozen,0);
            Check(frozen->GenerateMapBody(cfg),"immutable water-sand failure initializes");LoadRampAttrs(*frozen);
            const auto fixture=root/"MapGenerator/Tests/Fixtures/38347937-water-sand.state";
            Check(ReplayConnectionState(*frozen,fixture,true,true)==3,"the exact old map exposes all three sand diamonds in open water");
            const auto original=frozen->CaptureTerrainConnections();
            Check(MapGenConnections::Check(original).Count("shore_sand_in_water")==3,"the new water-side surface check catches defects with otherwise legal shoreline ports");
            frozen->RepairTerrainConnections(64,8,MapGenConnections::RepairScope::Shores);
            const auto repaired=frozen->CaptureTerrainConnections();
            const std::set<std::pair<int,int>> errors{{66,23},{70,23},{81,14}};
            for(const auto& entry:original.cells) {
                const auto& a=entry.second;const auto& b=repaired.cells.at(entry.first);
                if(errors.count(entry.first))Check(frozen->IsWaterTile(frozen->GetCellAt(entry.first.first,entry.first.second)),"each originally reported sand diamond returns to complete ordinary water");
                else Check(std::tie(a.tile,a.sub,a.level,a.ramp)==std::tie(b.tile,b.sub,b.level,b.ramp),"the frozen water-side repair preserves every other terrain cell, including shores and reefs");
            }
            Check(MapGenConnections::Check(repaired).HardErrors()==0,"the entire exact frozen map passes after repairing its three wet-side sand cells");
            auto locked=original;locked.cells.at({70,23}).locked=true;
            Check(MapGenConnections::ClearShoreWaterSides(locked)==2 && locked.cells.at({70,23}).tile==original.cells.at({70,23}).tile,"water-side normalization never overwrites an occupied cell");
            Check(MapGenConnections::ClearShoreWaterSides(locked)==0,"water-side normalization is idempotent when only a locked defect remains");
            WriteConnectionState(*frozen,output/"fixed-frozen.state");
            std::ofstream out(output/"fixed-frozen.txt");ForCells(*frozen,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
        }
        const auto dump=[&](const char* stage) {
            const auto name=std::string(capture?"original-":"fixed-")+stage;
            if(!capture || !std::filesystem::exists(output/(name+".state"))) {
                WriteConnectionState(*map,output/(name+".state"));
                std::ofstream out(output/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
            }
            const auto audit=map->AuditTerrainConnections();
            const auto*c=map->GetCellAt(70,23);std::printf("WATER-LAT stage=%s tile70,23=%d sand-in-water=%d hard=%d\n",stage,c->IsoTileTypeIndex,audit.Count("shore_sand_in_water"),audit.HardErrors());
        };
        map->GenerateSpecialTerrain();map->PrepareWaterShores();dump("water");map->InitRegions();map->MakeRegions();dump("regions");
        map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();dump("objects");
        map->PlanLandStructure();dump("hills");ReplayLegacySurface(*map);dump("lat");map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();dump("final");
        if(!capture)Check(map->AuditTerrainConnections().HardErrors()==0 && IncompleteStructuralImages(*map)==0,"fresh generation passes every hard constraint over the complete map, not only the old coordinates");
    }

    void ShoreLandWaterIntegrity()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,123);LoadTheaterFixture(*map,0);
        auto scene=map->CaptureTerrainConnections();scene.beachTile=map->greenTileIndex_;
        for(auto& entry:scene.cells)entry.second={map->waterTileIndex_+8,0,0,0,false,false};
        const int x=map->size_.mapWidth,y=map->size_.mapHeight;
        const auto stamp=[&](MapGenConnections::Snapshot& s,int tile,int ax,int ay) {
            for(const auto& f:s.shapes.at(tile).frames)s.cells.at({ax+f.x,ay+f.y})={tile,f.sub,f.z,f.ramp,false,false};
        };
        stamp(scene,map->shorePieces_+34,x,y-2);stamp(scene,map->waterTileIndex_,x,y);
        const auto original=scene;Check(MapGenConnections::Check(scene).Count("shore_land_side")>0,"the independent complete 2x2 water image crosses a shore land-side requirement");
        Check(MapGenConnections::FillShoreLandSides(scene)>0,"whole-image land fill stages a real correction");
        const auto audit=MapGenConnections::Check(scene);
        Check(audit.Count("shore_land_side")==0 && audit.Count("incomplete_image")==0 && audit.Count("effective_cell_overlap")==0,"shore fill preserves complete unique water images");
        for(int xx=0;xx<2;++xx) {
            Check(scene.cells.at({x+xx,y}).tile==scene.beachTile,"the dry edge becomes land in both lanes");
            const auto& wet=scene.cells.at({x+xx,y+1});const auto& shape=scene.shapes.at(wet.tile);
            Check(shape.kind==MapGenConnections::Kind::Water && shape.frames.size()==1,"the unaffected row stays water through complete single-cell artwork");
        }
        auto protectedWater=original;protectedWater.cells.at({x,y+1}).locked=true;MapGenConnections::FillShoreLandSides(protectedWater);
        for(int yy=0;yy<2;++yy)for(int xx=0;xx<2;++xx)Check(protectedWater.cells.at({x+xx,y+yy}).tile==map->waterTileIndex_,"an intersected water image with any protected frame remains intact");
        for(int reef:{7,8,14}) {
            auto protectedReef=original;stamp(protectedReef,map->waterTileIndex_+reef-1,x,y);const auto reference=protectedReef;
            MapGenConnections::FillShoreLandSides(protectedReef);
            for(const auto& f:reference.shapes.at(map->waterTileIndex_+reef-1).frames) {
                const auto& a=reference.cells.at({x+f.x,y+f.y});const auto& b=protectedReef.cells.at({x+f.x,y+f.y});
                Check(std::tie(a.tile,a.sub,a.level,a.ramp)==std::tie(b.tile,b.sub,b.level,b.ramp),"reef variants 7,8,14 retain every original effective frame");
            }
        }
    }

    void Shore3637062Capture()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto output=root/"MapGenerator/Release/ShoreFeedback3637062";
        std::filesystem::create_directories(output);
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        for(int vegetation:{100,50}) {
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
            settings.VegetationMinimums.assign(5,vegetation);settings.VegetationMaximums.assign(5,vegetation);
            settings.MinTiberium=settings.MaxTiberium=1375;map->SetSettings(settings);
            auto cfg=Config(mix(3637062u^0xB7E15162u),0,100,50);cfg.global=map->RollGlobalOptions(mix(3637062u^0x243F6A88u));
            cfg.randomSeed=cfg.global.seed04C;cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=50;cfg.connectivity=56;cfg.oreDensity=1;
            cfg.landType=RmLandType::Inland;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"reported shore input initializes");LoadRampAttrs(*map);
            const auto dump=[&](const char* stage) {
                const auto name=std::string("Original-v")+std::to_string(vegetation)+"-"+stage;
                if(!std::filesystem::exists(output/(name+".txt"))) {
                    std::ofstream out(output/(name+".txt"));ForCells(*map,[&](MapCell* c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
                    WriteConnectionState(*map,output/(name+".state"));
                }
                const auto audit=map->AuditTerrainConnections();std::ofstream(output/(name+".json"))<<audit.Json();
                const auto*c=map->GetCellAt(37,88);
                std::printf("SHORE3637062 vegetation=%d stage=%s hard=%d at37,88 tile=%d sub=%d level=%d water=%d\n",vegetation,stage,audit.HardErrors(),c->IsoTileTypeIndex,c->Height,c->Level,map->IsWaterTile(c));
            };
            map->GenerateSpecialTerrain();map->PrepareWaterShores();dump("water");
            map->InitRegions();map->MakeRegions();dump("regions");
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();dump("hills");
            ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();dump("final");
        }
    }

    int TreeNumber(const char* name)
    {
        if(!name || std::strncmp(name,"TREE",4)!=0)return 0;
        return std::atoi(name+4);
    }

    void VegetationDensity()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(314159u,0,0,0);
        cfg.overrideMapWidth=cfg.overrideMapHeight=100;cfg.global.vegetation=100;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"vegetation density reference initializes");LoadRampAttrs(*map);
        const auto reset=[&](int tile,int density=100) {
            map->globalOptions_.vegetation=density;map->terrainObjects_.clear();map->treeShoreDistance_.clear();
            ForCells(*map,[&](MapCell* c,int x,int y){c->IsoTileTypeIndex=tile;c->Height=c->SlopeIndex=0;c->Level=4;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(69)=map->WorkAt(x,y).Byte(71)=0;});
        };
        reset(0);map->PlaceGreenPatches();map->PlaceGreenPatches();
        const int legacy=static_cast<int>(map->terrainObjects_.size());
        std::map<std::string,int> counts;
        for(const auto& sample:std::vector<std::pair<std::string,int>>{{"clear",0},{"rough",map->roughTileIndex_},{"rough-lat",map->clearToRoughLatIndex_+5},
            {"sand",map->sandTileIndex_},{"sand-lat",map->clearToSandLatIndex_+5},{"green",map->greenTileIndex_},{"green-lat",map->clearToGreenLatIndex_+5}}) {
            reset(sample.second);map->RebuildVegetation();std::set<std::pair<int,int>> occupied;
            for(const auto& object:map->terrainObjects_) {
                const int number=TreeNumber(object.typeName);
                Check(number>=1 && number<=28 && number!=9 && (number<16 || number>18),"all generated trees use permitted persistent names");
                if(number==28)Check(sample.first.find("green")==0,"temperate TREE28 is exclusive to inland green and its LAT");
                Check(occupied.emplace(object.coords.X,object.coords.Y).second,"vegetation contains at most one object in every effective cell");
                if(sample.first.find("green")==0)Check(number==19 || number==28,"temperate inland green and its LAT contain only TREE19 and TREE28");
            }
            counts[sample.first]=static_cast<int>(occupied.size());
            const auto before=map->RNG();map->RebuildVegetation();auto after=map->RNG(),expected=before;
            Check(after.Next()==expected.Next() && map->terrainObjects_.size()==occupied.size(),"bulk vegetation placement is deterministic and consumes no terrain RNG");
            std::printf("VEGETATION-SURFACE name=%s trees=%d\n",sample.first.c_str(),counts[sample.first]);
        }
        std::printf("VEGETATION-MAX legacy=%d new=%d ratio=%.3f\n",legacy,counts["clear"],double(counts["clear"])/(std::max)(1,legacy));
        Check(legacy>100 && counts["clear"]>4804*1.45 && counts["clear"]<4804*1.55,"maximum vegetation rises another fifty percent above the verified previous maximum");
        for(const auto& name:{"rough","rough-lat"})Check(counts[name]>counts["clear"]*1.55 && counts[name]<counts["clear"]*1.65,"rough ground and its LAT have 1.6 times default tree density");
        for(const auto& name:{"sand","sand-lat"})Check(counts[name]>counts["clear"]*0.27 && counts[name]<counts["clear"]*0.33,"sand ground and its LAT have thirty percent of default tree density");
        Check(counts["green"]>0 && counts["green"]<counts["clear"]*0.115 && counts["green-lat"]==counts["green"],"inland green remains sparse and shares its LAT policy");
        reset(0,50);map->RebuildVegetation();const auto half=map->terrainObjects_.size();
        reset(0,0);map->RebuildVegetation();Check(map->terrainObjects_.empty() && half<static_cast<size_t>(counts["clear"]),"the vegetation slider remains monotonic and exactly zero disables all trees");
    }

    void VegetationOrdinarySlopes()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(314159u,0,0,0);
        cfg.overrideMapWidth=cfg.overrideMapHeight=100;cfg.global.vegetation=100;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"ordinary slope vegetation policy initializes");LoadRampAttrs(*map);
        const auto reset=[&](int tile,int slope) {
            map->terrainObjects_.clear();map->treeShoreDistance_.clear();
            ForCells(*map,[&](MapCell*c,int x,int y){c->IsoTileTypeIndex=tile;c->Height=0;c->SlopeIndex=slope;c->Level=4;c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y).Byte(71)=0;});
        };
        reset(0,0);map->RebuildVegetation();std::map<std::pair<int,int>,std::string> reference;
        for(const auto& o:map->terrainObjects_)reference[{o.coords.X,o.coords.Y}]=o.typeName;
        Check(reference.size()>100,"the default density comparison has a substantial deterministic population");
        int variants=0;
        for(const auto& family:std::vector<std::pair<int,int>>{{map->rampBaseIndex_,18},{map->rampSmoothIndex_,12}})
            for(int tile=family.first;tile<family.first+family.second;++tile) {
                const auto* attr=map->TileCellAttrAt(tile,0);Check(attr && attr->hasFrame && attr->rampType>0 && attr->rampType<19,"the vegetation reference uses an actual ordinary slope TMP");
                if(!attr || !attr->hasFrame || !attr->rampType || attr->rampType>=19)continue;
                reset(tile,attr->rampType);map->RebuildVegetation();map->PruneTerrainTrees();++variants;
                Check(map->terrainObjects_.size()==reference.size(),"every ordinary slope and smooth variant has the same planting probability as default terrain");
                for(const auto& o:map->terrainObjects_) {
                    const auto found=reference.find({o.coords.X,o.coords.Y});
                    Check(found!=reference.end() && found->second==o.typeName,"ordinary slopes preserve the default probability at every coordinate and the normal tree species policy");
                }
            }
        Check(variants==30,"all eighteen slope shapes and twelve smooth variants support ordinary vegetation");
        std::printf("VEGETATION-SLOPES variants=%d default-trees=%zu\n",variants,reference.size());
    }

    void VegetationSpecies()
    {
        auto map=std::make_unique<RandomMapGenerator>();Prepare(*map,314159u);LoadTheaterFixture(*map,0);
        const int x=map->size_.mapWidth,y=map->size_.mapHeight;
        ForCells(*map,[&](MapCell* c,int,int){c->IsoTileTypeIndex=0;c->Height=c->SlopeIndex=0;c->Level=4;});
        auto* cell=map->GetCellAt(x,y);int temperateLow=0,temperateHigh=0,snowLow=0,snowHigh=0;
        for(int theater:{0,1})for(int level:{4,8}) {
            map->config_.theater=theater;cell->Level=level;int favored=0;
            for(uint32_t i=0;i<12000;++i) {
                const int number=TreeNumber(map->TreeTypeForCell(cell,map->CoordHash(i,17,0x71EEu)));
                Check(number!=9 && (number<16 || number>18),"prohibited tree species are absent in every theater and height policy");
                if(theater==0)Check(number!=28 && number!=13 && number!=14 && (number<20 || number>24),"wet temperate tree species are reserved for coastal rough and green ground");
                favored+=theater==0?(number>=25 && number<=27):number>=20;
            }
            if(theater==0)(level==4?temperateLow:temperateHigh)=favored;
            else (level==4?snowLow:snowHigh)=favored;
        }
        Check(temperateHigh>temperateLow*2 && snowHigh>snowLow*1.5,"height eight increases temperate TREE25-27 and snow TREE20-28 weights");
        // Only the selection policy above varies theater; actual generated map
        // fixtures remain temperate as requested.
        map->config_.theater=0;cell->Level=4;
        const int shore=map->shorePieces_+40;
        const auto& attrs=map->tileCellAttrs_[shore];Check(!attrs.empty(),"large real shoreline metadata is available");
        const int ax=x+5,ay=y+5;
        map->PlaceWaterDetailTile(shore,ax|(ay<<16),0,4);
        int green=0,rough=0;
        for(int yy=ay-3;yy<=ay+attrs[0].cellsInY+2;++yy)for(int xx=ax-3;xx<=ax+attrs[0].cellsInX+2;++xx) {
            auto* c=map->GetCellAt(xx,yy);if(!c || map->IsShoreTile(c))continue;
            c->IsoTileTypeIndex=map->greenTileIndex_;
            if(map->TreeShoreDistance(c)<=1) {
                ++green;for(uint32_t i=0;i<200;++i) {
                    const int n=TreeNumber(map->TreeTypeForCell(c,i));
                    Check(n==13 || n==14 || (n>=20 && n<=24),"coastal green uses only the requested wet tree species");
                }
            }
            c->IsoTileTypeIndex=map->roughTileIndex_;
            if(map->TreeShoreDistance(c)<=2) {
                ++rough;std::set<int> species;for(uint32_t i=0;i<200;++i)species.insert(TreeNumber(map->TreeTypeForCell(c,i)));
                Check(species.count(13) && species.count(14) && species.count(20) && species.count(24),"coastal rough can place the complete temperate shore tree pool");
            }
            c->IsoTileTypeIndex=0;
        }
        Check(green>0 && rough>0,"shore policy is tested against actual occupied frames of a large sparse shoreline");
        map->config_.theater=1;cell->IsoTileTypeIndex=map->greenTileIndex_;
        Check(map->TreeDensityMultiplier(cell,123)==0 && map->TreeTypeForCell(cell,123)==nullptr,"noncoastal snow green never receives trees");
        map->config_.theater=0;cell->IsoTileTypeIndex=map->greenTileIndex_;
        Check(map->TreeDensityMultiplier(cell,123)<=0.1,"temperate inland green probability never exceeds one tenth of default");
    }

    void VegetationFinalMaps()
    {
        const auto output=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Release/VegetationQA/Maps";
        std::filesystem::create_directories(output);
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        for(uint32_t seed:{32241671u,37684046u}) {
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();settings.VegetationMinimums.assign(5,100);settings.VegetationMaximums.assign(5,100);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;cfg.landType=RmLandType::Inland;
            cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"dense vegetation whole-map sample initializes");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();
            std::set<std::pair<int,int>> positions;int trees=0;
            for(const auto& o:map->terrainObjects_) {
                Check(positions.emplace(o.coords.X,o.coords.Y).second,"final dense terrain objects never overlap one another");
                const int number=TreeNumber(o.typeName);if(!number)continue;++trees;
                const auto* c=map->GetCellAt(o.coords.X,o.coords.Y);
                Check(c && map->TreeDensityMultiplier(c,123)>0 && c->OverlayTypeIndex<0 && !(c->AltFlags&AltCellFlags_ContainsBuilding),"every dense tree remains on eligible final ground");
                Check(number!=9 && (number<16 || number>18),"dense full maps exclude all prohibited species");
                if(number==28)Check(map->IsGreenGroundTile(c) && map->TreeShoreDistance(c)>1,"every final temperate TREE28 belongs exclusively to inland green");
                if(map->IsGreenGroundTile(c) && map->TreeShoreDistance(c)>1)Check(number==19 || number==28,"final inland-green trees obey the rare TREE19/28 rule");
            }
            const auto audit=map->AuditTerrainConnections();
            Check(audit.HardErrors()==0 && IncompleteStructuralImages(*map)==0,"dense vegetation preserves every whole-map terrain hard constraint");
            const auto name=std::to_string(seed);std::ofstream(output/(name+".json"))<<audit.Json();
            {std::ofstream out(output/(name+".txt"));ForCells(*map,[&](MapCell* c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
            {std::ofstream out(output/(name+"-objects.txt"));for(const auto& o:map->terrainObjects_)out<<o.coords.X<<' '<<o.coords.Y<<' '<<o.typeName<<'\n';}
            if(audit.HardErrors())WriteConnectionState(*map,output/(name+".state"));
            std::printf("VEGETATION-FINAL seed=%u trees=%d objects=%zu hard=%d\n",seed,trees,map->terrainObjects_.size(),audit.HardErrors());
            Check(trees>100,"maximum density whole-map samples contain substantial vegetation");
        }
    }

    int MajorLandComponents(RandomMapGenerator& map)
    {
        const int side=map.size_.workSide;
        std::vector<uint8_t> seen(static_cast<size_t>(side)*side,0);
        const auto pass=[&](const MapCell* c) {
            if(!c || c->SlopeIndex<0 || c->SlopeIndex>=19)return false;
            if(c->OverlayTypeIndex>=74 && c->OverlayTypeIndex<=101)return true;
            if(map.IsWaterTile(c))return false;
            const auto* attr=map.TileCellAttrAt(c->IsoTileTypeIndex,c->Height);
            if(attr && attr->hasFrame) {
                const int land=map.LandTypeFromTerrainType(attr->terrainType);
                return land!=2 && land!=3;
            }
            return !map.IsCliffFamilyTile(c);
        };
        const int dx[4]={1,0,-1,0},dy[4]={0,1,0,-1};
        const int ea[4][2]={{1,2},{3,2},{0,3},{0,1}},eb[4][2]={{0,3},{0,1},{1,2},{3,2}};
        int major=0;
        ForCells(map,[&](MapCell* start,int sx,int sy) {
            if(seen[sx+side*sy] || !pass(start))return;
            std::vector<MapCell*> queue{start};seen[sx+side*sy]=1;int ordinary=0;
            for(size_t i=0;i<queue.size();++i) {
                auto* c=queue[i];const int x=c->MapCoords&0xffff,y=static_cast<uint32_t>(c->MapCoords)>>16;
                if(!c->SlopeIndex && map.IsWithinUsableArea({static_cast<int16_t>(x),static_cast<int16_t>(y)},true)
                    && (map.decorativeTerrain_.empty() || !(map.decorativeTerrain_[x+side*y]&3)))++ordinary;
                for(int d=0;d<4;++d) {
                    const int nx=x+dx[d],ny=y+dy[d];auto* n=map.GetCellAt(nx,ny);
                    if(!pass(n) || seen[nx+side*ny])continue;
                    if(CornerHeight(c,ea[d][0])!=CornerHeight(n,eb[d][0])
                        || CornerHeight(c,ea[d][1])!=CornerHeight(n,eb[d][1]))continue;
                    seen[nx+side*ny]=1;queue.push_back(n);
                }
            }
            if(ordinary>=64)++major;
        });
        return major;
    }

    void ConnectivitySweep()
    {
        const auto output=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Release/ConnectivityQA/Maps";
        std::filesystem::create_directories(output);
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        std::map<int,int> totals;
        for(uint32_t seed:{1931094269u,37684046u})for(int value:{100,75,50,49,25,1,0}) {
            auto map=std::make_unique<RandomMapGenerator>();
            auto settings=map->GetSettings();settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=cfg.global.seed04C;
            cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.landType=RmLandType::Inland;
            cfg.overrideMapWidth=seed==37684046u?100:80;cfg.overrideMapHeight=seed==37684046u?150:80;cfg.connectivity=value;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"connectivity sweep map initializes");LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();map->MakeRegions();
            Check(IncompleteStructuralImages(*map)==0,"every connectivity setting preserves complete structural footprints");
            if(value>=50) {
                const auto bridges=map->placedBridges_.size();map->PlaceLowBridges();
                Check(map->placedBridges_.size()==bridges,"high connectivity exhausts useful legal bridges while retaining the configured spacing");
            }
            const int majorBefore=MajorLandComponents(*map);
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();map->PlanLandStructure();
            ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            int ramps=0,bridgeCells=0,rampsArt=0;
            ForCells(*map,[&](MapCell* c,int,int){
                if(map->IsBigRampPiece(c))++rampsArt;
                if(c->OverlayTypeIndex>=74 && c->OverlayTypeIndex<=101)++bridgeCells;
                const int piece=c->IsoTileTypeIndex-map->slopeSetPiecesIndex_;
                if(piece!=0 && piece!=2 && piece!=4 && piece!=7)return;
                const auto& attrs=map->tileCellAttrs_[c->IsoTileTypeIndex];
                const auto first=std::find_if(attrs.begin(),attrs.end(),[](const TileCellAttr& a){return a.hasFrame;});
                if(first!=attrs.end() && c->Height==first-attrs.begin())++ramps;
            });
            totals[value]+=ramps+int(map->placedBridges_.size());
            const auto audit=map->AuditTerrainConnections();const int majorAfter=MajorLandComponents(*map);
            const auto name=std::to_string(seed)+"-c"+std::to_string(value);
            std::ofstream(output/(name+".json"))<<audit.Json();
            {std::ofstream out(output/(name+".txt"));ForCells(*map,[&](MapCell* c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
            if(audit.HardErrors())WriteConnectionState(*map,output/(name+".state"));
            for(const auto& issue:audit.issues)if(issue.hard)std::printf("CONNECTIVITY-ISSUE seed=%u value=%d code=%s x=%d y=%d\n",seed,value,issue.code.c_str(),issue.x,issue.y);
            std::printf("CONNECTIVITY seed=%u value=%d ramps=%d bridge-cells=%d bridges=%zu major=%d/%d hard=%d\n",seed,value,ramps,bridgeCells,map->placedBridges_.size(),majorBefore,majorAfter,audit.HardErrors());
            Check(audit.HardErrors()==0,"every density setting passes the entire final connection and height audit");
            Check(IncompleteStructuralImages(*map)==0,"final connectivity sweep preserves all effective structural cells");
            if(value==0)Check(rampsArt==0 && bridgeCells==0,"zero connectivity produces neither cliff ramp art nor bridge overlays");
            const int bridgeSpacing=30+(100-value);
            for(size_t i=0;i<map->placedBridges_.size();++i)for(size_t j=0;j<i;++j)
                Check(std::abs(map->placedBridges_[i].X-map->placedBridges_[j].X)>=bridgeSpacing
                    || std::abs(map->placedBridges_[i].Y-map->placedBridges_[j].Y)>=bridgeSpacing,
                    "every real-map bridge pair obeys the connectivity distance including necessary crossings");
            if(value>=50)Check(majorAfter<=majorBefore,"hill decoration cannot split an existing main land route at high connectivity");
        }
        std::printf("CONNECTIVITY-TOTAL zero=%d one=%d low=%d below=%d half=%d high=%d full=%d\n",totals[0],totals[1],totals[25],totals[49],totals[50],totals[75],totals[100]);
        Check(totals[0]==0 && totals[1]<totals[25] && totals[25]<totals[50] && totals[50]<totals[100],"aggregate connection count declines toward zero while preserving required main routes at fifty");
    }

    void ZeroDensityControls()
    {
        for(const auto land:{RmLandType::Inland,RmLandType::Archipelago}) {
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
            settings.MinTiberium=settings.MaxTiberium=0;settings.VegetationMinimums.assign(5,0);settings.VegetationMaximums.assign(5,0);map->SetSettings(settings);
            auto cfg=Config(123,0,100,60);cfg.global=map->RollGlobalOptions(123);cfg.landType=land;cfg.global.vegetation=0;cfg.connectivity=0;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"zero ore and vegetation controls initialize");LoadRampAttrs(*map);
            if(land==RmLandType::Inland)map->GenerateSpecialTerrain();else map->GenerateTerrain();
            map->PrepareWaterShores();map->InitRegions();map->MakeRegions();map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();
            map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            int ore=0,trees=0;ForCells(*map,[&](MapCell* c,int,int){if(map->ToTiberiumIdx(c->OverlayTypeIndex)>=0){++ore;std::printf("ZERO-ORE overlay=%d at=%d,%d \n",c->OverlayTypeIndex,c->MapCoords&0xffff,unsigned(c->MapCoords)>>16);}});
            for(const auto& obj:map->terrainObjects_)if(obj.typeName && (std::string(obj.typeName).find("TREE")==0 || std::string(obj.typeName).find("TIBTRE")==0))++trees;
            std::printf("ZERO-DENSITY land=%d ore=%d trees=%d\n",int(land),ore,trees);
            Check(ore==0 && trees==0,"zero density disables ore, ore pillars, ordinary trees and micro-island trees");
        }
    }

    void AutonomousSweepA(){AutonomousTerrainSweep(0);}
    void AutonomousSweepB(){AutonomousTerrainSweep(1);}
    void AutonomousSweepC(){AutonomousTerrainSweep(2);}
    void AutonomousSweepD(){AutonomousTerrainSweep(3);}
    void AutonomousSweepE(){AutonomousTerrainSweep(4);}
    void AutonomousSweepF(){AutonomousTerrainSweep(5);}
    void RampContinuationFeedback()
    {
        RampLatencyReplay(false,37684046u);
        if(!std::getenv("RMG_LATENCY_CAPTURE") && !std::getenv("RMG_LATENCY_BENCHMARK"))RampLatencyReplay(true,37684046u);
    }
    void RampLatencyFeedback()
    {
        RampLatencyReplay(false);
        if(!std::getenv("RMG_LATENCY_CAPTURE") && !std::getenv("RMG_LATENCY_BENCHMARK"))RampLatencyReplay(true);
    }

    void CheckCliffHeightFeedback(RandomMapGenerator& map,bool placedOriginal)
    {
        const auto scene=map.CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);
        int cliffIssues=0,steps=0;for(const auto&i:audit.issues)if(i.hard) {
            if(i.code!="shore_port")++cliffIssues;
            if(i.code=="unpainted_height_edge")++steps;
        }
        Check(cliffIssues==0,"reported seed has no disconnected ramp or ordinary cliff endpoints");
        Check(steps==0,"new cliff layout has no unpainted four-level flat-ground edges");
        Check(IncompleteStructuralImages(map)==0,"reported seed retains all effective cliff and ramp cells without overlap");
        int corridor=0;ForCells(map,[&](MapCell*c,int x,int y){if(x>=107 && x<=118 && y>=167 && y<=179 && c->IsoTileTypeIndex>=map.shoreTileIndex_ && c->IsoTileTypeIndex<map.shoreTileIndex_+40)++corridor;});
        if(placedOriginal)Check(corridor>=25,"the actual back-wall chain remains across the original missing corridor");
        std::map<std::tuple<int,int,int,int,int>,int> ports;
        for(size_t n=0;n<audit.pieces.size();++n) {
            const auto&p=audit.pieces[n];const auto&shape=scene.shapes.at(p.tile);if(shape.kind!=MapGenConnections::Kind::Cliff)continue;
            for(const auto&e:shape.ports)ports[{p.x+e.x,p.y+e.y,e.dir,e.side,p.datum}]=static_cast<int>(n);
        }
        const int dx[]={0,1,0,-1},dy[]={-1,0,1,0};
        for(const auto family:{std::pair<int,int>{1,2},{21,22}}) {
            int largeCount=0,smallCount=0;std::map<int,int> longest;
            for(const auto&p:audit.pieces){const auto&shape=scene.shapes.at(p.tile);if(shape.kind==MapGenConnections::Kind::Cliff){largeCount+=shape.slot==family.first;smallCount+=shape.slot==family.second;}}
            for(int tracked:{family.first,family.second})for(size_t root=0;root<audit.pieces.size();++root) {
                const auto& p=audit.pieces[root];if(scene.shapes.at(p.tile).kind!=MapGenConnections::Kind::Cliff || scene.shapes.at(p.tile).slot!=tracked)continue;
                for(int outgoing=0;outgoing<2;++outgoing) {
                    int id=static_cast<int>(root),end=outgoing,run=0;std::set<int> visited;
                    while(visited.insert(id).second) {
                        const auto&q=audit.pieces[id];const auto&shape=scene.shapes.at(q.tile);const int slot=shape.slot;
                        if(slot==tracked){++run;longest[tracked]=(std::max)(longest[tracked],run);}
                        else if(slot==family.first || slot==family.second)break;
                        else if(slot!=26 && slot!=29 && slot!=30 && slot!=33 && slot!=34 && slot!=38 && slot!=39 && slot!=40)break;
                        const auto&e=shape.ports[end];const auto n=ports.find({q.x+e.x+dx[e.dir],q.y+e.y+dy[e.dir],e.dir^2,e.side,q.datum});if(n==ports.end())break;
                        const auto&r=audit.pieces[n->second];const auto&other=scene.shapes.at(r.tile);int incoming=-1;
                        for(size_t k=0;k<other.ports.size();++k){const auto&f=other.ports[k];if(r.x+f.x==q.x+e.x+dx[e.dir] && r.y+f.y==q.y+e.y+dy[e.dir] && f.dir==(e.dir^2) && f.side==e.side)incoming=static_cast<int>(k);}
                        if(incoming<0)break;id=n->second;end=incoming^1;
                    }
                }
            }
            std::printf("CORNER family=%d/%d large=%d small=%d longest-large=%d longest-small=%d\n",family.first,family.second,largeCount,smallCount,longest[family.first],longest[family.second]);
            Check(largeCount>0 && smallCount>0 && largeCount*3>=smallCount && smallCount*3>=largeCount,"smallCount and largeCount front corners both remain represented in the reported map");
            Check(longest[family.first]<=3 && longest[family.second]<=3,"caps do not hide long runs of identical smallCount corner cliffs");
        }
    }

    void FrozenCliffHeightLayout()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        for(int theater:TestTheaters()) {
        auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);
        auto cfg=Config(mix(28739937u^0xB7E15162u),theater,100,60);cfg.global=map->RollGlobalOptions(mix(28739937u^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
        Check(map->GenerateMapBody(cfg),"the exact placed-cliff input initializes");LoadRampAttrs(*map);
        auto originalFinal=map->CaptureTerrainConnections();
        {std::ifstream failed(root/"MapGenerator/Tests/Fixtures/28739937-height-final.txt");int w,h,base;failed>>w>>h>>base;originalFinal.baseLevel=base;
        int x,y,t,sub,z,ramp;while(failed>>x>>y>>t>>sub>>z>>ramp)originalFinal.cells[{x,y}]={FrozenTemperateTile(t,theater),sub,z,ramp,false,false};}
        const auto reproduced=MapGenConnections::Check(originalFinal);int badHeight=0,badJoin=0;
        for(const auto&i:reproduced.issues) {
            if(i.code=="unpainted_height_edge" && i.x>=86 && i.x<=95 && i.y>=96 && i.y<=105)++badHeight;
            if(i.code=="cliff_port" && i.x>=107 && i.x<=118 && i.y>=165 && i.y<=180)++badJoin;
        }
        Check(badHeight>0 && badJoin>=2,"the frozen original final map independently reproduces both reported failures");
        std::ifstream in(root/"MapGenerator/Tests/Fixtures/28739937-height-refine-state.bin",std::ios::binary);
        const auto read=[&](auto&v){in.read(reinterpret_cast<char*>(&v),sizeof(v));};uint32_t magic=0,rngSize=0;int side=0;
        read(magic);read(rngSize);read(map->baseLevel_);read(map->genCode_);read(side);read(map->random25Flag_);
        Check(magic==0x57545232 && rngSize==sizeof(R250Random) && side==map->size_.workSide,"the exact pre-refinement state has the expected layout");if(!in || magic!=0x57545232)return;
        read(map->rng_);in.read(reinterpret_cast<char*>(map->workCells_),side*side*sizeof(WorkCell));uint32_t count=0;read(count);
        for(uint32_t i=0;i<count;++i){MapCell c;read(c);c.IsoTileTypeIndex=FrozenTemperateTile(c.IsoTileTypeIndex,theater);*map->GetCellAt(c.MapCoords&0xffff,static_cast<uint32_t>(c.MapCoords)>>16)=c;}
        read(count);map->decorativeTerrain_.resize(count);in.read(reinterpret_cast<char*>(map->decorativeTerrain_.data()),count);Check(static_cast<bool>(in),"the original work data, terrain, RNG and waterfall planes load completely");
        const auto random=map->RNG();map->RefineConnectedTiles(false);map->RepairWaterfallCliffSides();map->RefineConnectedTiles(true);map->RepairTerrainConnections();map->EnsureShoreBeach();CheckCliffHeightFeedback(*map,true);
        R250Random a=random,b=map->RNG();Check(a.Next()==b.Next(),"height-aware cliff repair consumes no main terrain RNG");
        if(!theater) {
        std::ofstream(root/"MapGenerator/Release/CliffHeightFeedback/Frozen-after.json")<<map->AuditTerrainConnections().Json();
        std::ofstream out(root/"MapGenerator/Release/CliffHeightFeedback/Frozen-after.txt");ForCells(*map,[&](MapCell*c,int xx,int yy){out<<xx<<' '<<yy<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
        }
        }
    }

    void CliffHeightReplay(bool live)
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();const auto qa=root/"MapGenerator/Release/CliffHeightFeedback";
        const bool capture=std::getenv("RMG_HEIGHT_CAPTURE")!=nullptr;const uint32_t seed=28739937u;
        const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
        auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
        auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"cliff-height feedback UI seed initializes");LoadRampAttrs(*map);
        const auto fixture=root/"MapGenerator/Tests/Fixtures/28739937-height-regions.bin";
        if(capture || live) {
            map->GenerateSpecialTerrain();map->PrepareWaterShores();
            if(capture) {
            Check(!std::filesystem::exists(fixture),"capture must not overwrite the original failing random state");
            if(std::filesystem::exists(fixture))return;
            std::ofstream out(fixture,std::ios::binary);const auto write=[&](const auto&v){out.write(reinterpret_cast<const char*>(&v),sizeof(v));};
            write(uint32_t(0x57545232));write(uint32_t(sizeof(R250Random)));write(map->baseLevel_);write(map->genCode_);write(map->size_.workSide);write(map->random25Flag_);write(map->rng_);
            out.write(reinterpret_cast<const char*>(map->workCells_),map->size_.workSide*map->size_.workSide*sizeof(WorkCell));
            std::vector<MapCell> cells;ForCells(*map,[&](MapCell*c,int,int){cells.push_back(*c);});write(uint32_t(cells.size()));out.write(reinterpret_cast<const char*>(cells.data()),cells.size()*sizeof(MapCell));
            write(uint32_t(map->decorativeTerrain_.size()));out.write(reinterpret_cast<const char*>(map->decorativeTerrain_.data()),map->decorativeTerrain_.size());Check(static_cast<bool>(out),"original full pre-region state is frozen");
            }
        } else {
            std::ifstream in(fixture,std::ios::binary);const auto read=[&](auto&v){in.read(reinterpret_cast<char*>(&v),sizeof(v));};uint32_t magic=0,rngSize=0;int side=0;
            read(magic);read(rngSize);read(map->baseLevel_);read(map->genCode_);read(side);read(map->random25Flag_);
            Check(magic==0x57545232 && rngSize==sizeof(R250Random) && side==map->size_.workSide,"cliff-height frozen state layout matches");if(!in || magic!=0x57545232)return;
            read(map->rng_);in.read(reinterpret_cast<char*>(map->workCells_),side*side*sizeof(WorkCell));uint32_t count=0;read(count);
            for(uint32_t i=0;i<count;++i){MapCell c;read(c);*map->GetCellAt(c.MapCoords&0xffff,static_cast<uint32_t>(c.MapCoords)>>16)=c;}
            read(count);map->decorativeTerrain_.resize(count);in.read(reinterpret_cast<char*>(map->decorativeTerrain_.data()),count);Check(static_cast<bool>(in),"original terrain, work state and RNG load completely");
        }
        const auto dump=[&](const char*stage) {
            const auto name=std::string(capture?"Before-":live?"Live-":"After-")+stage;
            std::ofstream out(qa/(name+".txt"));ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});
            const auto audit=map->AuditTerrainConnections();std::ofstream(qa/(name+".json"))<<audit.Json();
            std::printf("HEIGHT seed=%u stage=%s hard=%d fingerprint=%llu\n",seed,stage,audit.HardErrors(),Fingerprint(*map));
        };
        if(std::getenv("RMG_HEIGHT_CAPTURE_REFINEMENT")) {
            map->InitRegions();map->RebuildRegionBodies();map->NormalizeTerrainDatum();map->TrimUnwallableCliffRim();map->BuildCliffPlateaus();map->SmoothCliffShape();map->TrimUnwallableCliffRim();map->EnforceMaxLevelStep();
            map->ReseedRegions();map->ConnectRegions();map->FixCliffLevels();map->PlaceRiverbankRamps();map->EnsurePlateauReachability();map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->ResolveTerrainSeams();
            map->FillGreenPlaceholders();map->RepairRampCliffCorners();map->RepairWaterfallCliffSides();
            std::ifstream reference(root/"MapGenerator/Tests/Fixtures/28739937-height-refinement.txt");int w,h,base;reference>>w>>h>>base;int x,y,t,sub,z,ramp;bool same=true;
            while(reference>>x>>y>>t>>sub>>z>>ramp){const auto*c=map->GetCellAt(x,y);same&=c->IsoTileTypeIndex==t && c->Height==sub && c->Level==z && c->SlopeIndex==ramp;}
            Check(same,"refinement capture has exactly the original placed terrain, before any changed repair");
            const auto fixture=root/"MapGenerator/Tests/Fixtures/28739937-height-refine-state.bin";
            Check(!std::filesystem::exists(fixture),"refinement state capture never overwrites its original input");if(!same || std::filesystem::exists(fixture))return;
            std::ofstream out(fixture,std::ios::binary);const auto write=[&](const auto&v){out.write(reinterpret_cast<const char*>(&v),sizeof(v));};
            write(uint32_t(0x57545232));write(uint32_t(sizeof(R250Random)));write(map->baseLevel_);write(map->genCode_);write(map->size_.workSide);write(map->random25Flag_);write(map->rng_);
            out.write(reinterpret_cast<const char*>(map->workCells_),map->size_.workSide*map->size_.workSide*sizeof(WorkCell));
            std::vector<MapCell> cells;ForCells(*map,[&](MapCell*c,int,int){cells.push_back(*c);});write(uint32_t(cells.size()));out.write(reinterpret_cast<const char*>(cells.data()),cells.size()*sizeof(MapCell));
            write(uint32_t(map->decorativeTerrain_.size()));out.write(reinterpret_cast<const char*>(map->decorativeTerrain_.data()),map->decorativeTerrain_.size());Check(static_cast<bool>(out),"refinement ground, work state, RNG and waterfall marks are frozen");
            return;
        }
        dump("water");map->InitRegions();map->MakeRegions();dump("regions");if(!capture)CheckCliffHeightFeedback(*map,false);
        map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();dump("pre-hills");
        map->PlanLandStructure();dump("hills");ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();dump("final");if(!capture)CheckCliffHeightFeedback(*map,false);
    }

    void CliffHeightFeedback()
    {
        CliffHeightReplay(false);
        if(!std::getenv("RMG_HEIGHT_CAPTURE") && !std::getenv("RMG_HEIGHT_CAPTURE_REFINEMENT"))CliffHeightReplay(true);
    }

    void RampTerminalClearance()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        for(uint32_t seed:{44359937u,44466421u}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);auto cfg=Config(123,0,100,60);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            Check(map->GenerateMapBody(cfg),"frozen terminal clearance map initializes");LoadRampAttrs(*map);
            std::ifstream in(root/"MapGenerator/Tests/Fixtures"/(std::to_string(seed)+"-ramp-clearance.txt"));int width,height,base;in>>width>>height>>base;
            int x,y,t,h,z,sl;while(in>>x>>y>>t>>h>>z>>sl){auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=h;c->Level=z;c->SlopeIndex=sl;}
            map->RefineConnectedTiles(false);const auto scene=map->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);
            std::printf("TERMINAL CLEARANCE seed=%u errors=%d\n",seed,audit.HardErrors());
            std::ofstream(root/"MapGenerator/Release/RampJoinFeedback"/(std::to_string(seed)+"-clearance.json"))<<audit.Json();
            int rampErrors=0;
            for(const auto& i:audit.issues)if(i.hard && i.code=="cliff_port")for(const auto& p:audit.pieces)
                if(scene.shapes.at(p.tile).kind==MapGenConnections::Kind::Ramp && std::abs(p.x-i.x)+std::abs(p.y-i.y)<=7){++rampErrors;break;}
            Check(rampErrors==0,"all frozen neighbouring ramp and cliff chains close without frame collisions");
        }
    }

    void RampJoinFeedback()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        for(int theater:TestTheaters()) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);auto cfg=Config(123,theater,100,60);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            Check(map->GenerateMapBody(cfg),"frozen ramp join map initializes");LoadRampAttrs(*map);
            std::ifstream in(root/"MapGenerator/Tests/Fixtures/49387281-ramp-regions.txt");int width,height,base;Check(static_cast<bool>(in>>width>>height>>base),"the exact pre-hill failing geometry is frozen");
            int x,y,t,h,z,sl;while(in>>x>>y>>t>>h>>z>>sl){auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=FrozenTemperateTile(t,theater);c->Height=h;c->Level=z;c->SlopeIndex=sl;}
            const auto original=map->CaptureTerrainConnections();const auto before=map->AuditTerrainConnections();Check(before.HardErrors()>20,"the fixture reproduces the original broken ramp chains");
            const auto random=map->RNG();map->RefineConnectedTiles(false);
            auto after=map->AuditTerrainConnections();std::printf("RAMP FEEDBACK theater=%d before=%d after=%d\n",theater,before.HardErrors(),after.HardErrors());
            Check(after.HardErrors()==0,"the entire frozen map passes all structural connection constraints");
            Check(map->GetCellAt(178,133)->Level==0 && map->GetCellAt(162,132)->Level==0,"both exposed cliff feet contain lower ground instead of isolated upper squares");
            for(const auto xy:{std::pair<int,int>{178,132},{110,71},{162,132}})Check(LocalCliffOpenPorts(*map,xy.first,xy.second,6)==0,"every reported ramp chain closes all nearby endpoints");
            const auto repaired=map->CaptureTerrainConnections();
            for(const auto& piece:before.pieces)if(original.shapes.at(piece.tile).kind==MapGenConnections::Kind::Ramp)
                for(const auto& f:original.shapes.at(piece.tile).frames) {
                    const auto xy=std::make_pair(piece.x+f.x,piece.y+f.y);const auto& a=original.cells.at(xy);const auto& b=repaired.cells.at(xy);
                    Check(a.tile==b.tile && a.sub==b.sub && a.level==b.level && a.ramp==b.ramp,"every actual big-ramp frame remains untouched by the repair");
                }
            Check(IncompleteStructuralImages(*map)==0,"cliff and ramp effective cells retain complete unique owners");
            R250Random ra=random,rb=map->RNG();Check(ra.Next()==rb.Next(),"repair leaves the main generation random stream unchanged");
            if(!theater){std::ofstream(root/"MapGenerator/Release/RampJoinFeedback/After.json")<<after.Json();std::ofstream out(root/"MapGenerator/Release/RampJoinFeedback/After.txt");ForCells(*map,[&](MapCell*c,int xx,int yy){out<<xx<<' '<<yy<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
            map->MarkHillProtection();
            for(const auto xy:{std::pair<int,int>{110,73},{163,132}})Check(map->IsCliffFamilyTile(map->GetCellAt(xy.first,xy.second)) || map->workCells_[xy.first+map->size_.workSide*xy.second].Byte(69)!=0,"the true upper ramp landing is protected from later hill generation");
            map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            after=map->AuditTerrainConnections();std::printf("RAMP FEEDBACK final theater=%d errors=%d\n",theater,after.HardErrors());
            Check(after.HardErrors()==0,"hills, LATs and final cleanup preserve every repaired ramp chain");
            if(!theater){std::ofstream(root/"MapGenerator/Release/RampJoinFeedback/Final.json")<<after.Json();std::ofstream out(root/"MapGenerator/Release/RampJoinFeedback/Final.txt");ForCells(*map,[&](MapCell*c,int xx,int yy){out<<xx<<' '<<yy<<' '<<c->IsoTileTypeIndex<<' '<<c->Height<<' '<<c->Level<<' '<<c->SlopeIndex<<'\n';});}
        }
    }

    void OrdinaryTurnReference()
    {
        const auto path=rampDir.parent_path().parent_path().parent_path()/"MapGenerator"/"Tests"/"Fixtures"/"49387281-ordinary-turn.txt";
        auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);auto cfg=Config(123);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
        Check(map->GenerateMapBody(cfg),"the exact ordinary-turn map initializes");LoadRampAttrs(*map);
        std::ifstream in(path);int width,height,base;Check(static_cast<bool>(in>>width>>height>>base),"the screenshot's original full terrain is available");
        int x,y,t,h,z,sl;while(in>>x>>y>>t>>h>>z>>sl){auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=h;c->Level=z;c->SlopeIndex=sl;}
        Check(IncompleteStructuralImages(*map)==0,"the old turn input distinguishes complete-image wrong joins from cell overlap");
        Check(LocalCliffOpenPorts(*map,148,126,3)>=2,"the saved arrow location reproduces mismatched ordinary endpoints");
        const auto random=map->RNG();map->RefineConnectedTiles(false);
        {const auto path=rampDir.parent_path().parent_path().parent_path()/"MapGenerator/Release/TerrainGeometryQA/RulesOrdinary1.json";std::ofstream(path)<<map->AuditTerrainConnections().Json();}
        std::printf("ORDINARY remaining=%d hard=%d\n",LocalCliffOpenPorts(*map,148,126,3),map->AuditTerrainConnections().HardErrors());
        Check(LocalCliffOpenPorts(*map,148,126,3)==0,"the exact arrow turn closes all ordinary and ramp boundary endpoints through editor rules");
        Check(IncompleteStructuralImages(*map)==0,"whole-image repair preserves unique cliff and ramp cells");
        const auto hash=Fingerprint(*map);map->RefineConnectedTiles(false);Check(Fingerprint(*map)==hash,"connection repair reaches a stable result on the frozen map");
        R250Random a=random,b=map->RNG();Check(a.Next()==b.Next(),"full ordinary graph repair preserves the main random stream");
    }

    void BackRampCornerOwnership()
    {
        for(int theater:TestTheaters())for(int slot:{5,7,8,10}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,123,theater);
            const int ax=75,ay=75,tile=map->slopeSetPiecesIndex_+slot-1;
            auto scene=map->CaptureTerrainConnections();scene.cells.clear();
            const auto& shape=scene.shapes.at(tile);
            for(const auto& f:shape.frames)scene.cells[{ax+f.x,ay+f.y}]={tile,f.sub,f.z,f.ramp,false,false};
            const auto port=MapGenConnections::MicroRampEnd(slot);
            const auto cell=scene.cells.find({ax+port.x,ay+port.y});
            Check(cell!=scene.cells.end() && cell->second.level==4,"every back terminal belongs to the user-approved high pink ramp frame");
            MapGenConnections::Snapshot staged;
            const int cliff=map->shoreTileIndex_+21;
            Check(!MapGenConnections::StageReplacement(scene,{},{{ax+port.x,ay+port.y,cliff,0,true}},staged),"a cliff cannot replace an upper ramp frame even at a legal high-side seam");
        }
    }

    void OrdinaryFillerLoopReference()
    {
        for(int theater:TestTheaters())for(int datum:{0,4}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,123,theater);
            ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Height=0;c->Level=datum+4;c->SlopeIndex=0;});
            const int x=75,y=75;
            for(const auto q:{std::tuple<int,int,int>{0,0,34},{1,0,39},{1,1,33},{0,1,40}}) {
                auto*c=map->GetCellAt(x+std::get<0>(q),y+std::get<1>(q));c->IsoTileTypeIndex=map->shoreTileIndex_+std::get<2>(q)-1;
            }
            // A single sloped tile on otherwise flat ground was itself an
            // invalid test surface. Build all four cells around one lowered
            // vertex; the edge facing the filler loop stays flat at datum+4.
            for(int yy=y-1;yy<=y;++yy)for(int xx=x-2;xx<=x-1;++xx) {
                auto* c=map->GetCellAt(xx,yy);int z[4];
                for(int k=0;k<4;++k)z[k]=datum+4-((xx+(k==1 || k==2)==x-1) && (yy+(k>=2)==y));
                c->Level=datum+3;
                for(int slope=0;slope<19;++slope){c->SlopeIndex=slope;bool match=true;for(int k=0;k<4;++k)match&=CornerHeight(c,k)==z[k];if(match)break;}
                c->IsoTileTypeIndex=map->rampBaseIndex_+c->SlopeIndex-1;
            }
            auto* slope=map->GetCellAt(x-1,y);
            Check(map->AuditTerrainConnections().Count("ordinary_slope_edge")==0,"the filler-loop reference begins with a valid complete ordinary slope surface");
            const auto saved=*slope;const auto random=map->RNG();map->RefineConnectedTiles(false);
            for(int yy=0;yy<2;++yy)for(int xx=0;xx<2;++xx)Check(!map->IsCliffFamilyTile(map->GetCellAt(x+xx,y+yy)) && map->GetCellAt(x+xx,y+yy)->Level==datum+4,
                "a legal four-port filler loop without a facade becomes the surrounding plane even beside a slope and far from waterfalls");
            Check(slope->IsoTileTypeIndex==saved.IsoTileTypeIndex && slope->SlopeIndex==saved.SlopeIndex && slope->Level==saved.Level,
                "filler-loop removal leaves the adjacent slope cell intact");
            Check(map->AuditTerrainConnections().HardErrors()==0,"removing a filler loop preserves all ordinary slope vertices and structural constraints");
            R250Random a=random,b=map->RNG();Check(a.Next()==b.Next(),"filler-loop removal preserves the main random stream");
        }
    }

    void WaterfallSideReference()
    {
        const auto path=rampDir.parent_path().parent_path().parent_path()/"MapGenerator"/"Tests"/"Fixtures"/"49074546-side-contour.txt";
        for(int datum:{0,4}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);auto cfg=Config(123);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            Check(map->GenerateMapBody(cfg),"unchanged waterfall contour initializes");LoadRampAttrs(*map);
            ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Height=0;c->Level=datum;c->SlopeIndex=0;});
            std::ifstream in(path);int width,height,base;Check(static_cast<bool>(in>>width>>height>>base),"the unchanged historical contour is available");
            map->decorativeTerrain_.assign(static_cast<size_t>(map->size_.workSide)*map->size_.workSide,0);
            int x,y,t,h,l,sl;while(in>>x>>y>>t>>h>>l>>sl) {
                auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=h;c->Level=l+datum;c->SlopeIndex=sl;
                map->decorativeTerrain_[x+map->size_.workSide*y]=8;
            }
            for(const auto xy:{std::pair<int,int>{174,200},{175,199},{175,200}})map->GetCellAt(xy.first,xy.second)->Level=datum;
            map->GetCellAt(176,188)->Level=datum+4;
            const auto random=map->RNG();map->RepairWaterfallCliffSides();
            for(const auto xy:{std::pair<int,int>{174,200},{175,199},{175,200}})Check(map->GetCellAt(xy.first,xy.second)->Level==datum+4,
                "the exact original inside cells rise correctly while their historical contour stays unchanged");
            Check(map->GetCellAt(176,188)->Level==datum,"the exact original outside cell drops correctly on the unchanged contour");
            const auto hash=Fingerprint(*map);map->RepairWaterfallCliffSides();Check(hash==Fingerprint(*map),"side correction is idempotent");
            R250Random a=random,b=map->RNG();Check(a.Next()==b.Next(),"side correction preserves the random stream");
        }
    }

    void SparseBackCornerClearance()
    {
        for(int theater:TestTheaters())for(int family:{27,31}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,123,theater);
            ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Height=0;c->Level=0;c->SlopeIndex=0;});
            const int ax=75,ay=75;
            ForCells(*map,[&](MapCell*c,int x,int y){c->Level=x+y>=ax+ay+2?4:0;});
            const auto ramp=[&](int slot,int x,int y) {
                const int tile=map->slopeSetPiecesIndex_+slot-1;const auto*a=map->TileCellAttrAt(tile,0);
                for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                    const int sub=xx+yy*a->cellsInX;const auto*f=map->TileCellAttrAt(tile,sub);if(!f || !f->hasFrame)continue;
                    auto*c=map->GetCellAt(x+xx,y+yy);c->IsoTileTypeIndex=tile;c->Height=sub;c->Level=f->heightOffset;c->SlopeIndex=f->rampType;
                }
            };
            if(family==27){ramp(8,ax-2,ay+2);ramp(5,ax+2,ay-2);}
            else {ramp(6,ax-3,ay-1);ramp(7,ax-2,ay+1);ramp(9,ax-1,ay-3);ramp(10,ax+1,ay-2);}
            const auto put=[&](int x,int y,int slot,int sub=0,int z=4){auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=map->shoreTileIndex_+slot-1;c->Height=sub;c->Level=z;};
            if(family==27){put(ax,ay+1,29);put(ax+1,ay+1,33);put(ax+1,ay,29);}
            else {put(ax,ay+1,33);put(ax,ay,29);put(ax+1,ay,33);}
            const int fx=family==31?ax+2:ax,fy=family==31?ay+1:ay-1;
            put(fx-1,fy,18);put(fx,fy,18,1,0);
            // Keep the unmodelled continuation of the reference wall fixed.
            // This lock is outside the proposed sparse corner's footprint;
            // its low facade, rather than the lock, must reject compression.
            map->GetCellAt(fx,fy)->OverlayTypeIndex=1;
            Check(IncompleteStructuralImages(*map)==0,"the clearance input contains complete non-overlapping ramp and front wall images");
            map->RefineConnectedTiles(false);
            for(int yy=0;yy<2;++yy)for(int xx=0;xx<2;++xx) {
                const int slot=map->GetCellAt(ax+xx,ay+yy)->IsoTileTypeIndex-map->shoreTileIndex_+1;
                Check(slot!=27 && slot!=28 && slot!=31 && slot!=32,
                    "a nearby lower facade foot blocks decorative sparse back corner compression");
            }
            Check(map->GetCellAt(fx,fy)->IsoTileTypeIndex==map->shoreTileIndex_+17 && map->GetCellAt(fx,fy)->Height==1,
                "sparse corner rejection preserves the neighbouring complete front wall");
        }
    }

    void NarrowPlateauMerge()
    {
        for(bool closed:{false,true})for(bool blocked:{false,true}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);Prepare(*map,123);
            ForCells(*map,[&](MapCell*c,int x,int y){
                c->IsoTileTypeIndex=0;c->Height=0;c->SlopeIndex=0;c->Level=0;
                if(closed)c->Level=x>=70 && x<=85 && y>=70 && y<=85 && !(x>=76 && x<=79 && y>=76 && y<=79)?4:0;
                else if(y>=70 && y<=85 && ((x>=70 && x<=75) || (x>=80 && x<=85)))c->Level=4;
            });
            if(blocked)map->GetCellAt(77,77)->OverlayTypeIndex=1;
            const auto random=map->RNG();map->MergeNarrowCliffGaps();
            Check(map->GetCellAt(77,77)->Level==(!closed && !blocked?4:0),
                "separate plateaus merge across a four-cell raw gap while enclosed pits and occupied cells survive");
            R250Random a=random,b=map->RNG();Check(a.Next()==b.Next(),"plateau gap repair preserves the main random stream");
        }
    }

    void BigRampDiagonalFacade()
    {
        for(int theater:TestTheaters())for(int datum:{0,4})for(bool transpose:{false,true})for(bool blocked:{false,true}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,123,theater);
            const int x=75,y=75,high=datum+4;
            ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=0;c->Height=0;c->Level=high;c->SlopeIndex=0;});
            const auto at=[&](int u,int v){return map->GetCellAt(x+(transpose?v:u),y+(transpose?u:v));};
            const auto stamp=[&](int u,int v,int slot,int sub,int level){auto*c=at(u,v);c->IsoTileTypeIndex=map->shoreTileIndex_+slot-1;c->Height=sub;c->Level=level;};
            stamp(0,0,34,0,high);stamp(0,1,transpose?39:40,0,high);stamp(0,2,14,0,datum);
            stamp(-1,2,transpose?18:8,0,high);stamp(-1,3,transpose?18:8,1,datum);
            // Real sparse RAMP01 / RAMP04 frames, transposed geometrically.
            const int tile=map->slopeSetPiecesIndex_+(transpose?3:0);
            auto*lip=at(1,0);auto*toe=at(1,1);lip->IsoTileTypeIndex=toe->IsoTileTypeIndex=tile;
            lip->Height=transpose?1:3;toe->Height=transpose?2:6;lip->Level=high;toe->Level=datum;
            const auto lipImage=*lip,toeImage=*toe;
            if(blocked)at(-1,1)->OverlayTypeIndex=1;
            const auto before=Fingerprint(*map);const auto random=map->RNG();map->RepairRampCliffCorners();
            if(blocked)Check(before==Fingerprint(*map),"occupied diagonal ramp repair is atomic and leaves all terrain intact");
            else {
                Check(at(-1,1)->IsoTileTypeIndex==map->shoreTileIndex_+33 && at(-1,1)->Level==high,
                    "the diagonal facade has a high C34 shoulder behind each low wall");
                for(const auto uv:{std::pair<int,int>{-1,2},{0,1}}) {
                    const auto*c=at(uv.first,uv.second);
                    Check(c->IsoTileTypeIndex>=map->shoreTileIndex_+11 && c->IsoTileTypeIndex<=map->shoreTileIndex_+13 && c->Level==datum,
                        "the two diagonal low fillers form the continuous reference wall");
                }
                Check(at(-1,3)->IsoTileTypeIndex==0 && at(0,2)->IsoTileTypeIndex==0,
                    "the old protruding wall foot and corner are removed");
                const auto hash=Fingerprint(*map);map->RepairRampCliffCorners();Check(hash==Fingerprint(*map),"diagonal facade repair is idempotent");
            }
            Check(lip->IsoTileTypeIndex==lipImage.IsoTileTypeIndex && lip->Height==lipImage.Height && lip->Level==lipImage.Level
                && toe->IsoTileTypeIndex==toeImage.IsoTileTypeIndex && toe->Height==toeImage.Height && toe->Level==toeImage.Level,
                "diagonal repair preserves both real ramp subframes");
            R250Random a=random,b=map->RNG();Check(a.Next()==b.Next(),"diagonal facade repair preserves the terrain random stream");
        }
    }

    void WaterReefSpacing()
    {
        using MapGenConnections::XY;
        auto map = std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map, 0);
        auto cfg = Config(42, 0, 0, 0);
        cfg.overrideMapWidth = cfg.overrideMapHeight = 128;
        if (!map->GenerateMapBody(cfg)) {
            Check(false, "reef spacing fixture initializes");
            return;
        }
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            const bool pool = x >= 75 && x <= 119 && y >= 81 && y <= 162;
            const bool river = x >= 137 && x <= 142 && y >= 78 && y <= 178;
            const bool singleLane = x == 165 && y >= 78 && y <= 178;
            cell->IsoTileTypeIndex = pool || river || singleLane ? map->WaterFillTile() : 0;
            cell->Height = cell->SlopeIndex = 0;
            cell->Level = pool ? 4 : 0;
            cell->OverlayTypeIndex = -1;
            cell->AltFlags = 0;
        });
        const int rock = map->waterTileIndex_ + 13;
        map->GetCellAt(99, 115)->IsoTileTypeIndex = rock;
        map->DecorateWaterTiles();
        Check(map->GetCellAt(99, 115)->IsoTileTypeIndex == rock, "water decoration preserves a pre-existing reef");

        struct Reef { int slot = 0, neighbors = 0; std::vector<XY> cells; };
        std::map<XY, Reef> reefs;
        bool poolDecorated = false, riverDecorated = false;
        ForCells(*map, [&](MapCell* cell, int x, int y) {
            const int slot = cell->IsoTileTypeIndex - map->waterTileIndex_ + 1;
            if (slot != 7 && slot != 8 && slot != 14) return;
            const auto* frame = map->TileCellAttrAt(cell->IsoTileTypeIndex, cell->Height);
            if (!frame || !frame->hasFrame || frame->cellsInX < 1) {
                Check(false, "a reef uses a real native frame");
                return;
            }
            CheckCompleteTerrainImage(*map, x, y);
            auto& reef = reefs[{x - cell->Height % frame->cellsInX, y - cell->Height / frame->cellsInX}];
            reef.slot = slot;
            reef.cells.emplace_back(x, y);
            poolDecorated |= cell->Level == 4 && XY{x, y} != XY{99, 115};
            riverDecorated |= x >= 137 && x <= 142;
            Check(x != 165 || y <= 78 || y >= 178, "reefs keep a one-cell-wide river navigable end to end");
        });
        Check(poolDecorated && riverDecorated, "both a raised pool and a river receive sparse reef artwork");
        const auto spacing = [](const auto& reef) {
            return 25 + static_cast<int>(RandomMapGenerator::CoordHash(
                reef.first.first, reef.first.second, 0x82CC98u + reef.second.slot) % 16);
        };
        bool closeMixed = false;
        for (auto left = reefs.begin(); left != reefs.end(); ++left)
            for (auto right = std::next(left); right != reefs.end(); ++right) {
                int closest = (std::numeric_limits<int>::max)();
                for (const auto a : left->second.cells) for (const auto b : right->second.cells) {
                    const int dx = a.first - b.first, dy = a.second - b.second;
                    closest = (std::min)(closest, dx * dx + dy * dy);
                }
                if (left->second.slot == right->second.slot) {
                    const int gap = (std::max)(spacing(*left), spacing(*right));
                    Check(closest > gap * gap, "matching reefs respect the stricter of their drawn tile distances");
                } else {
                    Check(closest >= 5 * 5, "different reef images are at least five occupied tiles apart");
                    closeMixed |= closest < 25 * 25;
                }
                if (closest <= 30 * 30) {
                    ++left->second.neighbors;
                    ++right->second.neighbors;
                }
            }
        Check(closeMixed, "different reef images can appear near one another");
        for (const auto& entry : reefs)
            Check(entry.second.neighbors <= 2, "each reef has at most two other reefs within thirty tiles");
    }

    void WaterfallWaterRandomness()
    {
        for(int theater:TestTheaters())for(int family=0;family<4;++family) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,42+family,theater);
            const bool horizontal=family>=2,front=family==0 || family==2;
            ForCells(*map,[&](MapCell*c,int x,int y){const int u=(horizontal?x:y)-75,v=(horizontal?y:x)-75;
                c->IsoTileTypeIndex=u>=1 && u<9?map->waterTileIndex_+8:0;c->Height=0;c->SlopeIndex=0;c->Level=(front?v<2:v>=0)?4:0;});
            Check(map->BuildWaterfallMouth(75,75,family,6,0,1),"water decoration reference mouth fits");
            std::vector<std::pair<MapCell*,MapCell>> protectedArt;
            ForCells(*map,[&](MapCell*c,int,int){if(!map->IsWaterTile(c))protectedArt.emplace_back(c,*c);});
            map->DecorateWaterTiles();std::set<int> variants;
            ForCells(*map,[&](MapCell*c,int x,int y){
                if(!map->IsWaterTile(c) || map->decorativeTerrain_.empty() || !(map->decorativeTerrain_[x+map->size_.workSide*y]&8))return;
                variants.insert(c->IsoTileTypeIndex);CheckCompleteTerrainImage(*map,x,y);
            });
            Check(variants.size()>=3,"waterfall-adjacent water uses the ordinary randomized water pass instead of uniform tile nine");
            for(const auto&p:protectedArt)Check(p.first->IsoTileTypeIndex==p.second.IsoTileTypeIndex && p.first->Height==p.second.Height && p.first->Level==p.second.Level,
                "ordinary water randomization preserves waterfall caps and complete shore images");
        }
    }

    void TerrainGeometryFeedback()
    {
        TerrainGeometryReplay(false);
        TerrainGeometryReplay(true);
    }

    void WaterfallFlexibleCliffStarts()
    {
        const auto stamp=[&](RandomMapGenerator&map,int slot,int ax,int ay) {
            const auto*a=map.TileCellAttrAt(map.shoreTileIndex_+slot-1,0);
            for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                const int sub=xx+yy*a->cellsInX,z=map.CliffSubCellZ(slot,sub);if(z<0 || !map.TileCellHasFrame(map.shoreTileIndex_+slot-1,sub))continue;
                auto*c=map.GetCellAt(ax+xx,ay+yy);c->IsoTileTypeIndex=map.shoreTileIndex_+slot-1;c->Height=sub;c->Level=z;c->SlopeIndex=0;
            }
        };
        const int singles[4]={18,38,8,26},corners[4]={22,29,2,40};
        for(int theater:TestTheaters())for(int family=0;family<4;++family)for(bool corner:{false,true}) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);Prepare(*map,123,theater);
            const bool horizontal=family>=2,front=family==0 || family==2;const int normal=front?1:0;
            ForCells(*map,[&](MapCell*c,int x,int y){
                const int u=(horizontal?x:y)-75,v=(horizontal?y:x)-75;
                c->IsoTileTypeIndex=u>=1 && u<9?map->waterTileIndex_+8:0;c->Height=0;c->SlopeIndex=0;c->Level=(front?v<2:v>=0)?4:0;
            });
            Check(map->BuildWaterfallMouth(75,75,family,6,0,1),"flexible cap fixture assembles without a prescribed cliff");
            const int px=75+(horizontal?-1:normal),py=75+(horizontal?normal:-1);
            if(!corner)stamp(*map,family==0?15:family==1?35:family==2?5:23,75+(horizontal?-3:normal),75+(horizontal?normal:-3));
            else if(family==0)stamp(*map,23,px-2,py);
            else if(family==1)stamp(*map,23,px+1,py);
            else if(family==2)stamp(*map,35,px,py-2);
            else stamp(*map,15,px,py-2);
            // Reserve the unmodelled outer continuation. A deliberately open
            // reference strip must not be cleaned up as an orphan before the
            // tested waterfall interface is connected.
            ForCells(*map,[&](MapCell*c,int,int){if(c->IsoTileTypeIndex>=map->shoreTileIndex_ && c->IsoTileTypeIndex<map->shoreTileIndex_+40)c->OverlayTypeIndex=1;});
            // Only the tested start is offered a continuation; the opposite
            // end remains a reserved boundary in this local connection test.
            for(int u=10;u<=13;++u)for(int v=-3;v<=6;++v) {
                auto*c=map->GetCellAt(75+(horizontal?u:v),75+(horizontal?v:u));if(c)c->OverlayTypeIndex=1;
            }
            const auto random=map->RNG();map->RefineConnectedTiles(false);
            const auto*c=map->GetCellAt(px,py);const int result=c->IsoTileTypeIndex-map->shoreTileIndex_+1,expected=corner?corners[family]:singles[family];
            std::printf("flexible waterfall theater=%d family=%d corner=%d first=%d expected=%d\n",theater,family,corner,result,expected);
            Check(result==expected || (corner && family==1 && result==30),"a waterfall directly accepts a compatible single-cell strip or turn");
            map->FinalTerrainAudit();Check(map->terrainAudit_.cliffPartial==0,"flexible waterfall start preserves complete cliff images");
            R250Random a=random,b=map->RNG();Check(a.Next()==b.Next(),"cap connection search preserves main RNG");
        }
    }

    void FrozenWaterfallJoins()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        for(uint32_t seed:{15u,869380406u})for(int theater:TestTheaters()) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,theater);
            auto cfg=Config(seed,theater,100,60);cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
            Check(map->GenerateMapBody(cfg),"frozen waterfall initializes");LoadRampAttrs(*map);
            std::ifstream in(root/"MapGenerator"/"Tests"/"Fixtures"/(std::to_string(seed)+"-waterfall-input.txt"));
            int mw,mh,base,x,y,family,interior,low,code;in>>mw>>mh>>base>>x>>y>>family>>interior>>low>>code;
            Check(in.good() && mw==100 && mh==150,"original waterfall input and mouth coordinates load");
            map->baseLevel_=base;map->genCode_=code;
            int cx,cy,t,h,l,slope;
            while(in>>cx>>cy>>t>>h>>l>>slope) {
                auto*c=map->GetCellAt(cx,cy);c->IsoTileTypeIndex=(theater && t==493)?map->greenTileIndex_:t;c->Height=h;c->Level=l;c->SlopeIndex=slope;
                c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(cx,cy)=WorkCell();map->WorkAt(cx,cy).data[0]=c->MapCoords;
            }
            const auto before=CoastOpenPorts(*map);const auto rng=map->RNG();
            Check(map->BuildWaterfallMouth(x,y,family,interior,low,code),"original reported river mouth reconnects successfully");
            const auto after=CoastOpenPorts(*map);
            int unmatched=0;
            const int dx[4]={0,1,0,-1},dy[4]={-1,0,1,0};
            for(const auto&p:after) {
                if(before.count(p))continue;
                const auto [px,py,d,side,level]=p;
                const auto*n=map->GetCellAt(px+dx[d],py+dy[d]);bool cap=false;
                for(int f=0;f<4;++f)cap|=n && n->IsoTileTypeIndex>=map->waterFamily4Base_[f] && n->IsoTileTypeIndex<map->waterFamily4Base_[f]+4;
                if(!cap){++unmatched;std::printf("unmatched shore seed=%u theater=%d (%d,%d) d=%d side=%d level=%d\n",seed,theater,px,py,d,side,level);}
            }
            Check(unmatched==0,"all new bank endpoints connect by position, direction, side and elevation beyond the first shore");
            ForCells(*map,[&](MapCell*c,int px,int py){if(map->IsShoreTile(c) && !map->decorativeTerrain_.empty() && (map->decorativeTerrain_[px+map->size_.workSide*py]&8))CheckCompleteTerrainImage(*map,px,py);});
            R250Random a=rng,b=map->RNG();Check(a.Next()==b.Next(),"waterfall reconnection preserves main random stream");
            map->PrepareWaterShores();map->InitRegions();map->MakeRegions();map->RecalculateCellAttributes();map->PlanLandStructure();ReplayLegacySurface(*map);map->RecalculateCellAttributes();
            Check(OpenWaterfallCliffPorts(*map)==0,"cliff continuation beyond waterfall caps has no mismatched or exposed endpoint");
            int bareWaterEdges=0;
            ForCells(*map,[&](MapCell*c,int px,int py){
                if(!map->IsWaterTile(c) || map->decorativeTerrain_.empty() || !(map->decorativeTerrain_[px+map->size_.workSide*py]&8))return;
                for(const auto d:{std::pair<int,int>{1,0},{-1,0},{0,1},{0,-1}}) {
                    const auto*n=map->GetCellAt(px+d.first,py+d.second);if(!n || n->Level!=c->Level || n->SlopeIndex || map->IsShoreTile(n) || map->IsCliffFamilyTile(n) || map->IsRampArtCell(n))continue;
                    if(map->IsPlaceholderTile(n) || map->IsGreenGroundTile(n) || map->IsClearToSandLatTile(n))++bareWaterEdges;
                }
            });
            Check(bareWaterEdges==0,"reconnected banks leave no square sea holes directly touching bare land");

            std::printf("frozen waterfall seed=%u theater=%d new-open=%d\n",seed,theater,unmatched);
            if(!theater) {
                std::ofstream dump(root/"MapGenerator"/"Release"/"WaterfallJoinQA"/((std::getenv("RMG_WATERFALL_BASELINE")?"Before-mouth-":"After-mouth-")+std::to_string(seed)+".txt"));
                ForCells(*map,[&](MapCell*c,int px,int py){dump<<px<<' '<<py<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            }
        }
    }

    void NaturalWaterfallReference()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(15,0,100,60);
            cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"legacy waterfall frozen counterexample initializes");LoadRampAttrs(*map);
            const auto input=root/"MapGenerator/Tests/Fixtures/LegacyWater/15-regions.state";
            Check(ReplayConnectionState(*map,input,true,true)==3,"the checker rejects all three original dependent waterfall joins");
            Check(ReplayConnectionState(*map,input)==0,"the exact original waterfall layout repairs through the unchanged hard constraints");
        }
        int accepted=0;
        for(uint32_t seed:{7u,8u,14u,15u,17u,869380406u}) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);
            cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"natural waterfall seed initializes");LoadRampAttrs(*map);map->GenerateSpecialTerrain();
            std::vector<std::pair<MapCell*,MapCell>> source;
            ForCells(*map,[&](MapCell*c,int,int){for(int f=0;f<4;++f)if(c->IsoTileTypeIndex>=map->waterFamily4Base_[f] && c->IsoTileTypeIndex<map->waterFamily4Base_[f]+4){source.emplace_back(c,*c);break;}});
            accepted+=!source.empty();
            const auto rng=map->RNG();const auto before=Fingerprint(*map);Check(map->AddRiverWaterfalls()==0 && before==Fingerprint(*map),"a second river pass preserves the existing waterfall and quota");
            R250Random expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"river waterfall planner preserves main random stream");
            const auto diagnose=[&](const char* stage) {
                if(seed!=15)return;
                const auto audit=map->AuditTerrainConnections();
                const auto directory=root/"MapGenerator/Tests/Fixtures/LegacyWater";std::filesystem::create_directories(directory);
                if(audit.HardErrors() && !std::filesystem::exists(directory/(std::string("15-")+stage+".state")))WriteConnectionState(*map,directory/(std::string("15-")+stage+".state"));
                for(const auto& issue:audit.issues)if(issue.hard)std::printf("NATURAL-STAGE %s code=%s x=%d y=%d\n",stage,issue.code.c_str(),issue.x,issue.y);
            };
            map->PrepareWaterShores();map->InitRegions();map->MakeRegions();diagnose("regions");
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();map->RecalculateCellAttributes();diagnose("objects");
            map->PlanLandStructure();diagnose("hills");ReplayLegacySurface(*map);diagnose("lat");
            map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();diagnose("final");
            const int datum=source.empty()?0:source.front().second.Level-source.front().first->Level;
            for(const auto&p:source)Check(p.first->IsoTileTypeIndex==p.second.IsoTileTypeIndex && p.first->Height==p.second.Height && p.first->Level==p.second.Level-datum,
                "natural waterfall retains all frames and relative levels through the complete pipeline");
            CheckHeightRange(*map);Check(map->terrainAudit_.cliffPartial==0,"natural waterfall cliffs remain complete");
            Check(map->AuditTerrainConnections().HardErrors()==0 && IncompleteStructuralImages(*map)==0,"each natural waterfall map passes the complete surface, connection and ownership audit");
            if(!source.empty())Check(OpenWaterfallCliffPorts(*map)==0,"naturally placed falls retain all cliff endpoint connections through the complete pipeline");
            std::printf("natural waterfall seed=%u frames=%zu datum=%d\n",seed,source.size(),datum);
            std::ofstream dump(root/"MapGenerator"/"Release"/"WaterfallQA"/("natural-"+std::to_string(seed)+".txt"));
            ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
        }
        Check(accepted>=3,"fixed natural samples retain several valid waterfalls after stricter bank reconnection");
    }

    void CoastFeedbackReference()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(869380406u,0,100,60);
        cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;LoadTheaterFixture(*map,0);
        Check(map->GenerateMapBody(cfg),"current coast feedback fixture initializes");LoadRampAttrs(*map);
        std::ifstream input(root/"MapGenerator"/"Tests"/"Fixtures"/"869380406-coast-input.txt");
        int width,height,base;input>>width>>height>>base;Check(width==100 && height==150,"frozen coast feedback dimensions match");map->baseLevel_=base;
        int x,y,t,h,l,sl;while(input>>x>>y>>t>>h>>l>>sl) {
            auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=h;c->Level=l;c->SlopeIndex=sl;
            c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y)=WorkCell();
        }
        Check(input.eof(),"frozen installed coast input loads fully");
        const auto farLand=*map->GetCellAt(45,74);
        const auto beforePorts=CoastOpenPorts(*map);const int before=ShoreFragments(*map),localBefore=ShoreFragments(*map,52,64,5);
        std::vector<std::pair<MapCell*,MapCell>> protectedArt;
        ForCells(*map,[&](MapCell*c,int,int){if(map->IsRampArtCell(c) || c->SlopeIndex
            || c->IsoTileTypeIndex==map->waterTileIndex_+6 || c->IsoTileTypeIndex==map->waterTileIndex_+7
            || c->IsoTileTypeIndex==map->waterTileIndex_+13)protectedArt.emplace_back(c,*c);});
        const auto rng=map->RNG();map->RefineConnectedTiles(false);map->RefineConnectedTiles(true,false);map->EnsureShoreBeach();
        const int after=ShoreFragments(*map),localAfter=ShoreFragments(*map,52,64,5);const auto afterPorts=CoastOpenPorts(*map);
        std::printf("coast feedback fragments %d -> %d, reported seam %d -> %d, open ports %zu -> %zu\n",before,after,localBefore,localAfter,beforePorts.size(),afterPorts.size());
        Check(localBefore==2 && localAfter==0,"both overlapping pieces at the reported shore seam are replaced with complete art");
        Check(after<before,"local reconnection reduces existing incomplete shore images");
        Check(std::includes(beforePorts.begin(),beforePorts.end(),afterPorts.begin(),afterPorts.end()),"shore repair closes old gaps without creating new exposed ports");
        const auto*c=map->GetCellAt(28,84);const int slot=c->IsoTileTypeIndex-map->shorePieces_+1;
        Check(slot>=9 && slot<=11,"reported three shore12 pieces include a merged two-cell variant");
        Check(map->IsGreenGroundTile(map->GetCellAt(47,71)),"shore42 sparse land-side hole receives beach sand and LAT");
        Check(map->GetCellAt(45,74)->IsoTileTypeIndex==farLand.IsoTileTypeIndex && map->GetCellAt(45,74)->SlopeIndex==farLand.SlopeIndex,
            "shore42 second-ring land outside the occupied footprint remains unchanged");
        int bare=0;
        ForCells(*map,[&](MapCell*land,int cx,int cy){
            if(land->SlopeIndex || map->IsWaterTile(land) || map->IsShoreTile(land) || map->IsCliffFamilyTile(land) || map->IsRampArtCell(land))return;
            bool coast=false;for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx){const auto*n=map->GetCellAt(cx+xx,cy+yy);coast|=n && map->IsShoreTile(n);}
            if(coast && (map->IsPlaceholderTile(land) || map->IsGreenGroundTile(land) || map->IsClearToSandLatTile(land)
                || land->IsoTileTypeIndex==map->sandTileIndex_ || land->IsoTileTypeIndex==map->roughTileIndex_))bare+=!map->IsGreenGroundTile(land);
        });Check(bare==0,"all flat natural land within one cell of shore belongs to beach or beach LAT");
        for(const auto&p:protectedArt)Check(p.first->IsoTileTypeIndex==p.second.IsoTileTypeIndex && p.first->Height==p.second.Height
            && p.first->Level==p.second.Level && p.first->SlopeIndex==p.second.SlopeIndex,"coast repair and sand preserve reefs and exact slopes");
        ForCells(*map,[&](MapCell*cell,int cx,int cy){if((map->IsWaterTile(cell) || map->IsShoreTile(cell))
            && !map->decorativeTerrain_.empty() && (map->decorativeTerrain_[cx+map->size_.workSide*cy]&4))CheckCompleteTerrainImage(*map,cx,cy);});
        std::vector<int> word;
        for(const auto xy:{std::pair<int,int>{146,190},{147,189},{148,188},{149,187}})word.push_back(map->GetCellAt(xy.first,xy.second)->IsoTileTypeIndex);
        Check(word[0]!=word[2] || word[1]!=word[3],"actual installed feedback loses its repeated 46 46 facade word");
        map->FinalTerrainAudit();Check(map->terrainAudit_.cliffPartial==0,"installed cliff normalization retains complete artwork");
        const auto hash=Fingerprint(*map);map->RefineConnectedTiles(false);map->RefineConnectedTiles(true,false);map->EnsureShoreBeach();Check(hash==Fingerprint(*map),"coast normalization and beach are idempotent");
        R250Random expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"coast repair and sand consume no main random numbers");
        std::ofstream dump(root/"MapGenerator"/"Release"/"CoastQA"/"869380406-after.txt");
        ForCells(*map,[&](MapCell*cell,int cx,int cy){dump<<cx<<' '<<cy<<' '<<cell->IsoTileTypeIndex<<' '<<int(cell->Height)<<' '<<int(cell->Level)<<' '<<int(cell->SlopeIndex)<<'\n';});
    }

    void CoastHillProtectionReference()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        uint64_t beforeHash=0;int beforeRandom=0;int oldSlopes=0;
        for(int mode=0;mode<2;++mode) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto map=std::make_unique<RandomMapGenerator>();auto settings=map->GetSettings();
            settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(869380406u^0xB7E15162u),0,100,60);
            cfg.global=map->RollGlobalOptions(mix(869380406u^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;cfg.landType=RmLandType::Inland;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"shore hill reservation UI seed initializes");LoadRampAttrs(*map);
            std::ifstream frozen(root/"MapGenerator"/"Tests"/"Fixtures"/"869380406-pre-hills.bin",std::ios::binary);
            const auto read=[&](auto&value){frozen.read(reinterpret_cast<char*>(&value),sizeof(value));};
            uint32_t magic=0,rngSize=0;int side=0;read(magic);read(rngSize);read(map->baseLevel_);read(side);
            Check(magic==0x57464831 && rngSize==sizeof(R250Random) && side==map->size_.workSide,"frozen pre-hill state layout is valid");
            read(map->rng_);frozen.read(reinterpret_cast<char*>(map->workCells_),side*side*sizeof(WorkCell));
            uint32_t count=0;read(count);for(uint32_t i=0;i<count;++i){MapCell c;read(c);*map->GetCellAt(c.MapCoords&0xFFFF,static_cast<uint32_t>(c.MapCoords)>>16)=c;}
            read(count);map->startingPoints_.resize(count);for(auto&sp:map->startingPoints_)read(sp);
            read(count);std::vector<std::string> names(count);std::vector<CellStruct> objectCoords(count);
            for(uint32_t i=0;i<count;++i){read(objectCoords[i]);uint32_t length=0;read(length);names[i].resize(length);frozen.read(names[i].data(),length);}
            map->terrainObjects_.clear();for(uint32_t i=0;i<count;++i)map->terrainObjects_.emplace_back(objectCoords[i],names[i].c_str());
            read(count);map->decorativeTerrain_.resize(count);frozen.read(reinterpret_cast<char*>(map->decorativeTerrain_.data()),count);
            Check(static_cast<bool>(frozen),"frozen old pre-hill field, work cells, objects and RNG load completely");
            map->AddDecorativeTerrain();map->MarkTechBuildingProtection();
            std::set<std::pair<int,int>> beach;
            ForCells(*map,[&](MapCell*c,int x,int y){
                if(!map->IsShoreTile(c) || !map->TileCellHasFrame(c->IsoTileTypeIndex,c->Height))return;
                for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx) {
                    const auto*n=map->GetCellAt(x+xx,y+yy);
                    if(n && !n->SlopeIndex && !map->IsWaterTile(n) && !map->IsShoreTile(n) && !map->IsCliffFamilyTile(n) && !map->IsRampArtCell(n)
                        && !(n->AltFlags&AltCellFlags_ContainsBuilding))beach.emplace(x+xx,y+yy);
                }
            });
            // Stress the actual builders with the original bare-land material.
            // Both runs receive the same strip; the production pass paints it
            // before hills, and the explicit protection must work independently.
            for(const auto&xy:beach) {
                auto*c=map->GetCellAt(xy.first,xy.second);
                if(map->IsGreenGroundTile(c)){c->IsoTileTypeIndex=0;c->Height=0;}
            }
            auto random=map->RNG();const int randomValue=random.Next();
            if(!mode){beforeHash=Fingerprint(*map);beforeRandom=randomValue;}
            else Check(beforeHash==Fingerprint(*map) && beforeRandom==randomValue,"old and new hill passes receive identical map and RNG input");
            const auto farMark=map->WorkAt(45,74).Byte(69);
            if(mode)map->MarkHillProtection();
            else {
                // Exact old behaviour: mark only the first bare neighbour.
                ForCells(*map,[&](MapCell*c,int x,int y){
                    if(map->IsBigRampPiece(c) || (!map->IsShoreTile(c) && !map->IsCliffFamilyTile(c)))return;
                    for(const auto d:{std::pair<int,int>{0,-1},{1,-1},{1,0},{1,1},{0,1},{-1,1},{-1,0},{-1,-1}}) {
                        const auto*n=map->GetCellAt(x+d.first,y+d.second);if(!n || !map->IsPlaceholderTile(n))continue;
                        auto&w=map->WorkAt(x+d.first,y+d.second);w.Byte(69)=1;
                        if(map->IsShoreTile(c))*reinterpret_cast<double*>(w.data+2)=0.5;break;
                    }
                });
            }
            if(mode) {
                Check(beach.count({47,70})!=0 && map->WorkAt(47,70).Byte(69)!=0 && !map->CanHostSlope(47,70),"required shore42 beach cell is reserved before slope generation");
                Check(beach.count({45,74})==0 && map->WorkAt(45,74).Byte(69)==farMark,"sparse shore bounding rectangle does not reserve second-ring land");
            }
            map->BuildHillHeightField();map->BuildElevationGrid();map->ApplyElevationLevels();map->FinalizeElevationSlopes();map->MergeSlopeBlocks();
            map->RemoveCliffsOverRamps();map->RefineConnectedTiles(false);
            int slopes=0;for(const auto&xy:beach){const auto*c=map->GetCellAt(xy.first,xy.second);slopes+=c->SlopeIndex!=0;}
            if(!mode)oldSlopes=slopes;else Check(slopes==0 && map->GetCellAt(47,70)->SlopeIndex==0,"all reserved beach cells stay flat through actual hill builders");
            std::printf("shore protection mode=%d adjacent-slopes=%d cell47,70-slope=%d cell45,74-mark=%d\n",mode,slopes,map->GetCellAt(47,70)->SlopeIndex,map->WorkAt(45,74).Byte(69));
            ReplayLegacySurface(*map);map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();
            if(mode)Check(map->IsGreenGroundTile(map->GetCellAt(47,70)) && !map->GetCellAt(47,70)->SlopeIndex,
                "required beach survives LATs, attribute recalculation and final cleanup");
            std::ofstream dump(root/"MapGenerator"/"Release"/"CoastQA"/(mode?"hills-after.txt":"hills-before.txt"));
            ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
        }
        Check(oldSlopes>0,"the shared input exposes the old incomplete shore protection");
    }

    void ConnectedStripMerging()
    {
        for(bool shore:{false,true})for(int variant=0;variant<4;++variant) {
            auto map=std::make_unique<RandomMapGenerator>();LoadTheaterFixture(*map,0);Prepare(*map,17);
            const int ground = shore ? map->WaterFillTile() : 0;
            ForCells(*map,[&](MapCell*c,int,int){c->IsoTileTypeIndex=ground;c->Height=0;c->Level=0;c->SlopeIndex=0;});
            const int singles[]={4,12,20,28},walls[]={8,18,26,38};
            const int groups[]={1,9,17,25},wallGroups[]={5,15,23,35};
            const int single=shore?singles[variant]:walls[variant],base=shore?map->shorePieces_:map->shoreTileIndex_;
            const bool vertical=shore?(variant==1 || variant==3):(variant==1 || variant==3);
            if(!shore)ForCells(*map,[&](MapCell*c,int x,int y){c->Level=(vertical?x>75:y>75)?4:0;});
            const auto*a=map->TileCellAttrAt(base+single-1,0);
            for(int n=0;n<2;++n)for(int yy=0;yy<a->cellsInY;++yy)for(int xx=0;xx<a->cellsInX;++xx) {
                const int sub=xx+yy*a->cellsInX;if(!map->TileCellHasFrame(base+single-1,sub))continue;
                auto*c=map->GetCellAt(75+xx+(vertical?0:n),75+yy+(vertical?n:0));
                c->IsoTileTypeIndex=base+single-1;c->Height=static_cast<uint8_t>(sub);c->Level=shore?0:map->CliffSubCellZ(single,sub);
            }
            if(shore) {
                // Close both ends with real editor-compatible coast images.
                // An isolated two-piece strip is intentionally invalid and
                // cannot exercise the strict replacement acceptance gate.
                static const int closure[4][5][3]={{{-2,0,31},{-2,-2,23},{0,-2,17},{2,-2,15},{2,0,7}},{{0,-2,15},{-2,-2,23},{-2,0,25},{-2,2,31},{0,2,7}},{{-2,0,23},{-2,2,31},{0,2,1},{2,2,7},{2,0,15}},{{0,2,31},{2,2,7},{2,0,9},{2,-2,15},{0,-2,23}}};
                for(const auto& q:closure[variant]) {
                    const int tile=base+q[2]-1;const auto* shape=map->TileCellAttrAt(tile,0);
                    for(int sub=0;sub<shape->cellsInX*shape->cellsInY;++sub)if(map->TileCellHasFrame(tile,sub)) {
                        auto*c=map->GetCellAt(75+q[0]+sub%shape->cellsInX,75+q[1]+sub/shape->cellsInX);
                        Check(c->IsoTileTypeIndex==ground,"the closed coast fixture has no actual-cell overlap");
                        c->IsoTileTypeIndex=tile;c->Height=sub;
                    }
                }
                Check(map->AuditTerrainConnections().HardErrors()==0,"the strip merger starts from a complete closed coastline");
            }
            if(!shore) {
                const auto ramp=[&](int slot,int x,int y) {
                    const int t=map->slopeSetPiecesIndex_+slot-1;const auto*a=map->TileCellAttrAt(t,0);
                    for(int sub=0;sub<a->cellsInX*a->cellsInY;++sub) {
                        const auto*f=map->TileCellAttrAt(t,sub);if(!f || !f->hasFrame)continue;
                        auto*c=map->GetCellAt(x+sub%a->cellsInX,y+sub/a->cellsInX);
                        c->IsoTileTypeIndex=t;c->Height=sub;c->Level=f->heightOffset;c->SlopeIndex=f->rampType;
                    }
                };
                if(variant==0){ramp(2,72,74);ramp(1,77,74);}
                if(variant==1){ramp(3,74,72);ramp(4,74,77);}
                if(variant==2){ramp(6,72,73);ramp(7,73,75);ramp(5,77,73);}
                if(variant==3){ramp(9,73,72);ramp(10,75,73);ramp(8,73,77);}
                Check(IncompleteStructuralImages(*map)==0,"strip merger reference has complete ramp terminals");
            }
            const auto rng=map->RNG();map->RefineConnectedTiles(shore,false);
            const auto*c=map->GetCellAt(75,75);const int result=c->IsoTileTypeIndex-base+1,wide=shore?groups[variant]:wallGroups[variant];
            std::printf("strip shore=%d source=%d result=%d\n",shore,single,result);
            Check(result>=wide && result<wide+3,"two identical one-cell pieces merge into a legal two-cell variant");
            if(shore)CheckCompleteTerrainImage(*map,75,75);else {map->FinalTerrainAudit();Check(map->terrainAudit_.cliffPartial==0,"merged wall has a complete footprint");}
            R250Random expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"strip merger preserves main random stream");
        }

        // A closed native coast, with two different wide neighbors above and
        // an existing pair of identical wide pieces below.
        using namespace MapGenConnections;
        auto map=std::make_unique<RandomMapGenerator>();
        LoadTheaterFixture(*map,0);
        Prepare(*map,17);
        ForCells(*map,[&](MapCell* cell,int,int) {
            cell->IsoTileTypeIndex=map->WaterFillTile();
            cell->Height=cell->Level=cell->SlopeIndex=0;
            cell->OverlayTypeIndex=-1;
        });
        const int shore = map->shorePieces_-1;
        const auto water = map->CaptureTerrainConnections();
        Snapshot island;
        const std::vector<Placement> shoreRing{
            {80,120,shore+23},{88,120,shore+15},{80,122,shore+31},{88,122,shore+7},
            {82,120,shore+17},{84,120,shore+20},{85,120,shore+20},{86,120,shore+18},
            {82,122,shore+1},{84,122,shore+1},{86,122,shore+4},{87,122,shore+4}
        };
        if (!StageReplacement(water,{},shoreRing,island)) {
            Check(false,"the native shore strip regression can be assembled");
            return;
        }
        map->ApplyTerrainConnectionChanges(island);
        for (int x=82; x<=85; ++x) map->protectedLandRouteCells_.emplace(x,122);
        const auto original = map->CaptureTerrainConnections();
        auto before = MapGenConnections::Check(original);
        AuditShoreStyle(original,before);
        Check(before.HardErrors()==0 && before.Count("shore_strip_repeat")==3,
            "the intact ring contains narrow and wide identical art pairs");
        map->FinishNativeStraightStrips();
        const auto settled = map->CaptureTerrainConnections();
        auto after = MapGenConnections::Check(settled);
        AuditShoreStyle(settled,after);
        Check(settled.cells.at({84,120}).tile==shore+19,
            "merging two single shores avoids the different variants on both sides");
        Check(settled.cells.at({82,122}).tile!=settled.cells.at({84,122}).tile,
            "two existing identical wide shore images get distinct art");
        Check(after.HardErrors()==0 && after.Count("shore_strip_repeat")==0
            && PreservesLandAccess(original,settled) && settled.cells.at({82,122}).locked && settled.cells.at({84,122}).locked,
            "retiling preserves whole native shore joins and the reserved route surface");
        const auto fingerprint = Fingerprint(*map);
        map->FinishNativeStraightStrips();
        Check(Fingerprint(*map)==fingerprint,"the final strip pass leaves the settled ring unchanged");
    }

    void LargeShoreReference()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        for(int theater:TestTheaters()) {
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(869380406u,theater,100,60);
            cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;LoadTheaterFixture(*map,theater);
            Check(map->GenerateMapBody(cfg),"large shore fixture initializes");LoadRampAttrs(*map);
            std::ifstream in(root/"MapGenerator"/"Tests"/"Fixtures"/"869380406-art-input.txt");
            int width,height,base;in>>width>>height>>base;map->baseLevel_=base;
            int x,y,t,h,l,sl;while(in>>x>>y>>t>>h>>l>>sl) {
                t=FrozenTemperateTile(t,theater);
                auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=h;c->Level=l;c->SlopeIndex=sl;
                c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y)=WorkCell();
            }
            std::vector<std::pair<MapCell*,MapCell>> protectedArt;
            ForCells(*map,[&](MapCell*c,int,int){if(map->IsCliffFamilyTile(c) || map->IsRampArtCell(c) || c->SlopeIndex
                || c->IsoTileTypeIndex==map->waterTileIndex_+6 || c->IsoTileTypeIndex==map->waterTileIndex_+7
                || c->IsoTileTypeIndex==map->waterTileIndex_+13)protectedArt.emplace_back(c,*c);});
            map->RefineConnectedTiles(true,false);
            const auto ports=CoastOpenPorts(*map);
            const auto rng=map->RNG();map->RefineConnectedTiles(true);
            Check(ports==CoastOpenPorts(*map),"large coasts preserve all original exterior connection ports");
            int totals[2]={};std::vector<std::pair<int,int>> anchors[2];
            ForCells(*map,[&](MapCell*c,int cx,int cy){
                if(c->IsoTileTypeIndex!=map->shorePieces_+40 && c->IsoTileTypeIndex!=map->shorePieces_+41)return;
                const int kind=c->IsoTileTypeIndex-map->shorePieces_-40;
                const auto*a=map->TileCellAttrAt(c->IsoTileTypeIndex,0);
                const std::pair<int,int> anchor{cx-c->Height%a->cellsInX,cy-c->Height/a->cellsInX};
                if(std::find(anchors[kind].begin(),anchors[kind].end(),anchor)==anchors[kind].end()) {
                    for(const auto&prior:anchors[kind])Check(std::abs(prior.first-anchor.first)>=45 || std::abs(prior.second-anchor.second)>=45,
                        "same landmark coast appears at most once in any forty-five-cell square");
                    anchors[kind].push_back(anchor);++totals[kind];
                }
                CheckCompleteTerrainImage(*map,cx,cy);
            });
            std::printf("large coast theater=%d shore41=%d shore42=%d\n",theater,totals[0],totals[1]);
            Check(totals[0]>0 && (theater || totals[1]>0),"landmark shores fit real coastline where surface clearances allow");
            for(const auto&p:protectedArt)Check(p.first->IsoTileTypeIndex==p.second.IsoTileTypeIndex
                && p.first->Height==p.second.Height && p.first->Level==p.second.Level && p.first->SlopeIndex==p.second.SlopeIndex,
                "large shores preserve reefs and exact cliff/ramp art");
            ForCells(*map,[&](MapCell*c,int cx,int cy){if((map->IsShoreTile(c) || map->IsWaterTile(c))
                && !map->decorativeTerrain_.empty() && (map->decorativeTerrain_[cx+map->size_.workSide*cy]&4))CheckCompleteTerrainImage(*map,cx,cy);});
            const auto hash=Fingerprint(*map);map->RefineConnectedTiles(true);Check(hash==Fingerprint(*map),"large shore placement is idempotent");
            R250Random expected=rng,actual=map->RNG();Check(expected.Next()==actual.Next(),"large coast pass preserves main random stream");
            std::ofstream dump(root/"MapGenerator"/"Release"/"VarietyQA"/("large-coast-"+std::to_string(theater)+".txt"));
            ForCells(*map,[&](MapCell*c,int cx,int cy){dump<<cx<<' '<<cy<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
        }
    }

    void FrozenCliffRuns()
    {
        const auto root=rampDir.parent_path().parent_path().parent_path();
        const char* contourOutput=std::getenv("RMG_CONTOUR_OUTPUT");
        const auto contourRoot=contourOutput?root/contourOutput:root/"MapGenerator/Release/FlowQA";
        for(uint32_t seed:{862388203u,869183062u,869380406u})for(int vary:{0,1}) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(mix(seed^0xB7E15162u),0,100,60);
            cfg.global=map->RollGlobalOptions(mix(seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;
            cfg.overrideMapWidth=100;cfg.overrideMapHeight=150;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"frozen feedback terrain initializes");LoadRampAttrs(*map);
            std::ifstream input(root/"MapGenerator"/"Tests"/"Fixtures"/(std::to_string(seed)+"-frozen-terrain.txt"));
            Check(static_cast<bool>(input),"frozen feedback source is available");
            int width,height,base,exits;input>>width>>height>>base>>exits;
            Check(width==100 && height==150,"frozen feedback map dimensions match");
            map->baseLevel_=base;map->plannedCliffExits_.clear();
            for(int i=0;i<exits;++i){int x,y;input>>x>>y;map->plannedCliffExits_.push_back({static_cast<int16_t>(x),static_cast<int16_t>(y)});}
            int x,y,t,h,l,slope,enabled;
            while(input>>x>>y>>t>>h>>l>>slope>>enabled) {
                auto*c=map->GetCellAt(x,y);c->IsoTileTypeIndex=t;c->Height=h;c->Level=l;c->SlopeIndex=slope;
                c->OverlayTypeIndex=-1;c->AltFlags=0;map->WorkAt(x,y)=WorkCell();map->WorkAt(x,y).Byte(74)=static_cast<uint8_t>(enabled);
            }
            std::vector<std::pair<MapCell*,int>> oldLevels;
            ForCells(*map,[&](MapCell*c,int,int){oldLevels.emplace_back(c,c->Level);});
            std::vector<std::pair<MapCell*,MapCell>> protectedArt;
            ForCells(*map,[&](MapCell*c,int,int){if(map->IsWaterTile(c) || map->IsShoreTile(c) || map->IsRampArtCell(c))protectedArt.emplace_back(c,*c);});
            const int shortBefore=ShortTurnWindows(*map);
            const auto contourStarted=GetTickCount64();
            if(vary)map->VaryCliffRuns();
            if(vary)std::printf("CONTOUR-PERF seed=%u ms=%llu\n",seed,GetTickCount64()-contourStarted);
            const int shortAfter=ShortTurnWindows(*map);
            std::printf("frozen seed=%u short-turn-windows=%d -> %d\n",seed,shortBefore,shortAfter);
            if(vary)Check(shortAfter*4<=shortBefore*3,"fixed old cliff input loses at least a quarter of repeated short-turn windows");
            int reshaped=0;for(const auto&p:oldLevels)reshaped+=p.first->Level!=p.second;
            std::printf("frozen seed=%u reshaped=%d\n",seed,reshaped);
            if(vary)Check(reshaped>=20,"frozen feedback contour actually changes instead of being skipped");
            for(const auto&p:protectedArt)Check(p.first->IsoTileTypeIndex==p.second.IsoTileTypeIndex
                && p.first->Height==p.second.Height && p.first->Level==p.second.Level && p.first->SlopeIndex==p.second.SlopeIndex,
                "frozen run reshaping preserves exact existing shore and ramp art");
            const auto heightDir=contourRoot/(vary?"height-after":"height-before");
            std::filesystem::create_directories(heightDir);
            {std::ofstream dump(heightDir/(std::to_string(seed)+".txt"));
            ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});}
            map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->RepairRampCliffCorners();
            map->FinalTerrainAudit();CheckHeightRange(*map);
            Check(map->terrainAudit_.cliffPartial==0,"frozen cliff replay preserves complete pieces");
            const auto dir=contourRoot/(vary?"frozen-after":"frozen-before");
            std::filesystem::create_directories(dir);std::ofstream dump(dir/(std::to_string(seed)+".txt"));
            ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            std::printf("frozen seed=%u vary=%d cliffs=%d\n",seed,vary,map->terrainAudit_.cliffCells);
        }
    }

    void CurrentFeedback()
    {
        struct Fixture { uint32_t seed; int width,height; };
        for (const auto f : {Fixture{862116687u,80,80},Fixture{862388203u,100,150},Fixture{869003296u,80,80},Fixture{869183062u,100,150},Fixture{869380406u,100,150}}) {
            const auto mix=[](uint32_t v){v^=v>>16;v*=0x85EBCA6Bu;v^=v>>13;v*=0xC2B2AE35u;return v^(v>>16);};
            auto map=std::make_unique<RandomMapGenerator>();
            auto settings=map->GetSettings();settings.VegetationMinimums.assign(5,50);settings.VegetationMaximums.assign(5,50);map->SetSettings(settings);
            auto cfg=Config(mix(f.seed^0xB7E15162u),0,100,60);
            cfg.global=map->RollGlobalOptions(mix(f.seed^0x243F6A88u));cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=60;
            cfg.overrideMapWidth=f.width;cfg.overrideMapHeight=f.height;cfg.landType=RmLandType::Inland;
            LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"current feedback seed initializes");LoadRampAttrs(*map);
            ULONGLONG start=GetTickCount64();
            const auto elapsed=[&](const char* stage){auto now=GetTickCount64();std::printf("feedback seed=%u stage=%s ms=%llu\n",f.seed,stage,now-start);start=now;};
            map->GenerateSpecialTerrain();map->PrepareWaterShores();elapsed("water");
            map->InitRegions();map->MakeRegions();elapsed("regions");
            map->RecalculateCellAttributes();map->CreateStartingPoints();map->AddTechBuildings();map->AddTiberium();map->FinishRegionPlanning();elapsed("objects");
            map->RecalculateCellAttributes();map->RecalculateCellAttributes();map->PlanLandStructure();elapsed("hills");
            ReplayLegacySurface(*map);elapsed("lat");map->RecalculateCellAttributes();map->PruneTerrainTrees();map->Cleanup();map->Done();elapsed("final");
            ForCells(*map,[&](MapCell*c,int x,int y){
                if(c->SlopeIndex<1 || c->SlopeIndex>4)return;
                const int sx[]={0,1,0,-1,0},sy[]={0,0,1,0,-1};
                const auto*n=map->GetCellAt(x+sx[c->SlopeIndex],y+sy[c->SlopeIndex]);
                if(n && !map->IsRampArtCell(n) && !map->IsCliffFamilyTile(n))
                    {if(n->Level!=c->Level+1)std::printf("landing mismatch seed%u (%d,%d) L%d S%d next L%d S%d\n",f.seed,x,y,c->Level,c->SlopeIndex,n->Level,n->SlopeIndex);Check(n->Level==c->Level+1,"straight ramp high edge has a matching landing");}
            });
            ForCells(*map,[&](MapCell*c,int,int) {
                if(c->OverlayTypeIndex!=92 && c->OverlayTypeIndex!=94 && c->OverlayTypeIndex!=96 && c->OverlayTypeIndex!=98)return;
                const auto*a=map->TileCellAttrAt(c->IsoTileTypeIndex,c->Height);const int land=a?map->LandTypeFromTerrainType(a->terrainType):c->LandType;
                Check(land!=2 && land!=6,"finished feedback maps retain dry ground below every bridge endpoint lane");
            });
            map->FinalTerrainAudit();CheckHeightRange(*map);Check(map->terrainAudit_.cliffPartial==0,"current feedback preserves complete cliff art");
            Check(map->AuditTerrainConnections().HardErrors()==0,"every complete current feedback map satisfies all native terrain constraints");
            char feedbackStage[32]={};GetEnvironmentVariableA("RMG_FEEDBACK_STAGE",feedbackStage,sizeof(feedbackStage));
            const auto dir=rampDir.parent_path().parent_path().parent_path()/"MapGenerator"/"Release"/"FlowQA"/(feedbackStage[0]?feedbackStage:"after");
            std::filesystem::create_directories(dir);std::ofstream dump(dir/(std::to_string(f.seed)+".txt"));
            ForCells(*map,[&](MapCell*c,int x,int y){dump<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});
            std::printf("feedback seed=%u highs=%d pits=%d islands=%d objects=%zu\n",f.seed,map->decorativeHighlands_,map->decorativePits_,map->decorativeIslands_,map->terrainObjects_.size());
        }
    }

    void CliffPerformance()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(748800788u, 0, 100, 20);
        cfg.global = map->RollGlobalOptions(794160468u);
        cfg.randomSeed = static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity = 100;
        cfg.global.waterAmount = cfg.waterAmount = 20;
        cfg.overrideMapWidth = cfg.overrideMapHeight = 100;
        cfg.landType = RmLandType::Inland;
        LoadTheaterFixture(*map, 0);
        ULONGLONG start = GetTickCount64();
        const auto elapsed = [&](const char* name) {
            const auto now = GetTickCount64();
            std::printf("timing %s=%llu ms\n", name, now - start);
            start = now;
        };
        Check(map->GenerateMapBody(cfg), "corner-ramp performance fixture initializes");
        LoadRampAttrs(*map);
        map->GenerateSpecialTerrain(); map->PrepareWaterShores();
        elapsed("water");
        const auto trace = [&](const char* stage) {
            for (const CellStruct p : {CellStruct{96,91}, CellStruct{100,156}})
            {
                const auto* c = map->GetCellAt(p.X, p.Y);
                std::printf("corner22 %s (%d,%d) L%d C%d/h%d slope%d\n", stage, p.X, p.Y,
                    c->Level, c->IsoTileTypeIndex - map->shoreTileIndex_ + 1, c->Height, c->SlopeIndex);
            }
        };
        map->InitRegions(); map->PlaceLowBridges();
        elapsed("init");
        map->RebuildRegionBodies(); map->NormalizeTerrainDatum(); map->TrimUnwallableCliffRim();
        elapsed("regions");
        map->BuildCliffPlateaus();
        elapsed("plateaus");
        map->SmoothCliffShape(); map->TrimUnwallableCliffRim(); map->EnforceMaxLevelStep();
        elapsed("shape");
        map->ReseedRegions(); map->ConnectRegions(); map->FixCliffLevels();
        const int riverRamps = map->PlaceRiverbankRamps();
        std::printf("riverbank placed=%d\n", riverRamps);
        map->EnsurePlateauReachability();
        elapsed("ramps");
        map->PlaceCliffs(); trace("placed"); elapsed("cliffs");
        map->CorrectCliffTiles(); trace("corrected");
        map->RepairCliffPieces(); trace("repaired");
        map->ResolveTerrainSeams(); map->FillGreenPlaceholders(); elapsed("seams");
        map->PlanLandStructure(); trace("hills"); elapsed("hills");
        CheckHeightRange(*map);
        map->FinalTerrainAudit();
        Check(map->terrainAudit_.cliffPartial == 0, "corner ramp fixture has complete final cliff pieces");
    }

    void RampCliffDirection()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(3156527215u, 0, 100, 40);
        cfg.global = map->RollGlobalOptions(783600671u);
        cfg.randomSeed = static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity = 100;
        cfg.global.waterAmount = cfg.waterAmount = 40;
        cfg.overrideMapWidth = 100;
        cfg.overrideMapHeight = 150;
        cfg.landType = RmLandType::Inland;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "reported rectangular cliff fixture initializes");
        LoadRampAttrs(*map);
        map->GenerateSpecialTerrain();
        map->PrepareWaterShores();
        auto trace = [&](const char* stage) {
            std::printf("direction134 %s\n", stage);
            for (int y = 118; y <= 124; ++y)
            {
                for (int x = 131; x <= 137; ++x)
                {
                    const auto* c = map->GetCellAt(x, y);
                    std::printf(" (%d,%d)=%d/%d/%d/%d", x, y,
                        c->Level, c->IsoTileTypeIndex, c->Height, c->SlopeIndex);
                }
                std::printf("\n");
            }
        };
        map->InitRegions();
        map->PlaceLowBridges();
        map->RebuildRegionBodies();
        map->NormalizeTerrainDatum();
        map->BuildCliffPlateaus();
        map->SmoothCliffShape();
        map->TrimUnwallableCliffRim();
        map->EnforceMaxLevelStep();
        map->ReseedRegions();
        map->ConnectRegions();
        map->FixCliffLevels();
        map->EnsurePlateauReachability();
        trace("height");
        map->PlaceCliffs();
        trace("placed");
        map->CorrectCliffTiles();
        trace("corrected");
        map->RepairCliffPieces();
        trace("repaired");
        map->ResolveTerrainSeams();
        map->FillGreenPlaceholders();
        trace("regions");
        map->PlanLandStructure();
        trace("hills");
    }

    #include "CoastPreservationTests.inl"

    void CoastReachProbe()
    {
        auto map=std::make_unique<RandomMapGenerator>();auto cfg=Config(4194877831u,0,100,40);
        cfg.global=map->RollGlobalOptions(781845687u);cfg.randomSeed=static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity=100;cfg.global.waterAmount=cfg.waterAmount=40;
        cfg.overrideMapWidth=cfg.overrideMapHeight=80;cfg.landType=RmLandType::Inland;
        LoadTheaterFixture(*map,0);Check(map->GenerateMapBody(cfg),"coast reach probe initializes");LoadRampAttrs(*map);
        const auto dump=[&](const char*name){std::ofstream out(rampDir.parent_path().parent_path().parent_path()/"MapGenerator"/"Release"/"FlowQA"/name);
            ForCells(*map,[&](MapCell*c,int x,int y){out<<x<<' '<<y<<' '<<c->IsoTileTypeIndex<<' '<<int(c->Height)<<' '<<int(c->Level)<<' '<<int(c->SlopeIndex)<<'\n';});};
        map->GenerateSpecialTerrain();map->PrepareWaterShores();map->InitRegions();
        map->RebuildRegionBodies();map->NormalizeTerrainDatum();map->TrimUnwallableCliffRim();map->BuildCliffPlateaus();
        map->SmoothCliffShape();map->TrimUnwallableCliffRim();map->EnforceMaxLevelStep();dump("CoastBeforeReseed.txt");map->ReseedRegions();dump("CoastAfterReseed.txt");
        map->ConnectRegions();dump("CoastAfterConnect.txt");map->FixCliffLevels();dump("CoastAfterFix.txt");map->PlaceRiverbankRamps();dump("CoastBeforeReach.txt");
        map->EnsurePlateauReachability();dump("CoastAfterReach.txt");
        map->PlaceCliffs();map->CorrectCliffTiles();map->RepairCliffPieces();map->ResolveTerrainSeams();map->FillGreenPlaceholders();map->RepairRampCliffCorners();
        dump("CoastAfterCliffs.txt");Check(UnreachablePlateauCells(*map)==0,"coast probe has no stranded plateau");
    }

    void CoastClearance()
    {
        for (int fixture : {0, 1})
        for(int theater:TestTheaters())
        for (RmLandType land : {RmLandType::Inland, RmLandType::Mountainous})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(fixture ? 4194877831u : 3477447095u, theater, 100, 40);
            cfg.global = map->RollGlobalOptions(fixture ? 781845687u : 773178343u);
            cfg.randomSeed = static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity = 100;
            cfg.global.waterAmount = cfg.waterAmount = 40;
            cfg.overrideMapWidth = cfg.overrideMapHeight = 80;
            cfg.landType = land;
            LoadTheaterFixture(*map, theater);
            Check(map->GenerateMapBody(cfg), "reported eighty-by-eighty coastal cliff fixture initializes");
            LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();
            map->PrepareWaterShores();
            const int initialDatum = map->baseLevel_;
            struct CoastCell { MapCell* cell; int tile, height, level; };
            std::vector<CoastCell> coast;
            ForCells(*map, [&](MapCell* c, int, int) {
                if (map->IsWaterTile(c) || map->IsShoreTile(c))
                    coast.push_back({c, c->IsoTileTypeIndex, c->Height, c->Level});
            });
            Check(!coast.empty(), "reported fixture contains water and shore");
            auto inspect = [&](const char* stage) {
                const auto scene=map->CaptureTerrainConnections();const auto audit=MapGenConnections::Check(scene);
                Check(audit.HardErrors()==0,"coastal high ground obeys every native surface, ownership and connection rule");
                const auto coastalDatums=CoastalTransactionDatums(*map,scene,audit);
                int nearHigh = 0, gaps = 0;
                ForCells(*map, [&](MapCell* c, int x, int y) {
                    if (map->IsWaterTile(c) || map->IsShoreTile(c) || map->IsCliffFamilyTile(c)
                        || map->IsRampArtCell(c)) return;
                    bool nearCoast = false;
                    for (int dy = -2; dy <= 2; ++dy)
                    for (int dx = -2; dx <= 2; ++dx)
                    {
                        const MapCell* n = map->GetCellAt(x + dx, y + dy);
                        if (n && (map->IsWaterTile(n) || map->IsShoreTile(n))
                            && c->Level >= n->Level + 4) nearCoast = true;
                    }
                    if (!nearCoast) return;
                    // A validated waterfall deliberately joins a cliff to shore.
                    // Its exposed-edge checks below still apply.
                    if((map->decorativeTerrain_.empty() || !(map->decorativeTerrain_[x+map->size_.workSide*y]&8))
                        && !coastalDatums.count({x,y}))++nearHigh;
                    const int dx[4] = {1,0,-1,0}, dy[4] = {0,1,0,-1};
                    for (int d = 0; d < 4; ++d)
                    {
                        const MapCell* n = map->GetCellAt(x + dx[d], y + dy[d]);
                        if (n && c->Level >= n->Level + 4 && !map->IsCliffFamilyTile(n)
                            && !map->IsRampArtCell(n))
                        {
                            if (gaps < 5) std::printf("coast gap %s (%d,%d) L%d/t%d -> L%d/t%d\n",
                                stage, x, y, c->Level, c->IsoTileTypeIndex, n->Level, n->IsoTileTypeIndex);
                            ++gaps;
                        }
                    }
                });
                std::printf("coast theater=%d land=%d stage=%s near-high=%d gaps=%d\n",
                            theater, static_cast<int>(land), stage, nearHigh, gaps);
                Check(nearHigh == 0, "coast apron has enough space for complete cliff footprints");
                return gaps;
            };
            const auto originalCoast=map->CaptureTerrainConnections();
            map->InitRegions();
            map->MakeRegions();
            const std::vector<CellStruct> reportedPoints = fixture
                ? std::vector<CellStruct>{{104,122}, {39,81}, {81,39}}
                : std::vector<CellStruct>{{56,94}, {84,104}};
            for (const CellStruct pos : reportedPoints)
            {
                const auto* c = map->GetCellAt(pos.X, pos.Y);
                const bool arcPoint = fixture && (pos.X == 39 || pos.Y == 39);
                Check(c && c->Level >= 0 && c->Level <= RandomMapGenerator::kMaxTerrainLevel,
                      "reported point retains legal terrain without requiring the cliff to disappear");
                if (arcPoint)
                    for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        const auto* n = map->GetCellAt(pos.X + dx, pos.Y + dy);
                        Check(n && std::abs(n->Level - c->Level) <= 4,
                              "new contour near the former arc neck retains legal single-level transitions");
                    }
                std::printf("initial-layout point=(%d,%d) level=%d tile=%d\n",
                            pos.X, pos.Y, c->Level, c->IsoTileTypeIndex);
            }
            const int gaps = inspect("regions");
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial == 0, "reported corner has no partial footprint before hills");
            const int unreachable = UnreachablePlateauCells(*map,&originalCoast);
            if(unreachable) {
                const auto out=std::filesystem::path("MapGenerator/Release/CoastPreservationQA");std::filesystem::create_directories(out);
                WriteConnectionState(*map,out/("unreachable-"+std::to_string(fixture)+"-"+std::to_string(static_cast<int>(land))+".state"));
            }
            if (unreachable && theater == 0 && land == RmLandType::Inland)
                for (int y = 24; y <= 58; ++y)
                {
                    std::printf("pocket row %d:", y);
                    for (int x = 80; x <= 116; ++x)
                    {
                        const auto* c = map->GetCellAt(x, y);
                        const char v = !c ? ' ' : map->IsWaterTile(c) ? '~' : map->IsShoreTile(c) ? 'w'
                            : c->SlopeIndex ? '/' : map->IsCliffFamilyTile(c) ? '#'
                            : static_cast<char>('0' + c->Level);
                        std::printf("%c", v);
                    }
                    std::printf("\n");
                }
            Check(unreachable == 0, "reported map keeps plateau exits after shoreline retreat");
            const auto regionSurface=map->CaptureTerrainConnections();
            map->PlanLandStructure();
            const int hillGaps = inspect("hills");
            CheckCoastPreservation(*map,coast,initialDatum-map->baseLevel_,&regionSurface);
            Check(map->AuditTerrainConnections().HardErrors()==0,"the complete coastal hill layout satisfies connection, surface and ownership constraints");
            map->FinalTerrainAudit();
            Check(gaps == 0 && hillGaps == 0, "reported wet dense map has no bare cliff drop beside shore");
            Check(map->terrainAudit_.cliffPartial == 0, "reported map retains complete cliff footprints");
            Check(map->terrainAudit_.cliffCells > 0, "shore clearance preserves cliffs away from water");
            CheckHeightRange(*map);
        }
    }

    void WaterPipeline()
    {
        for(int theater:TestTheaters())
        for (uint32_t seed : { 7u, 42u, 2026u })
        {
            uint64_t first = 0;
            for (int repeat = 0; repeat < 2; ++repeat)
            {
                auto map = std::make_unique<RandomMapGenerator>();
                MapGenConfig cfg = Config(seed, theater);
                cfg.landType = theater ? RmLandType::Inland : RmLandType::Mountainous;
                cfg.global = map->RollGlobalOptions(seed);
                cfg.global.waterAmount = 35;
                cfg.waterAmount = 35;
                LoadTheaterFixture(*map,theater);
                Check(map->GenerateMapBody(cfg), "wet map initialization");
                LoadRampAttrs(*map);
                map->GenerateSpecialTerrain();
                map->PrepareWaterShores();
                const int datumBefore = map->baseLevel_;
                struct Protected { MapCell* cell; int tile, height, level; };
                std::vector<Protected> coast;
                ForCells(*map, [&](MapCell* c, int, int) {
                    if (map->IsWaterTile(c) || map->IsShoreTile(c))
                        coast.push_back(Protected{ c, c->IsoTileTypeIndex, c->Height, c->Level });
                });
                Check(!coast.empty(), "wet fixture contains shore or water");
                map->InitRegions();
                map->MakeRegions();
                CheckCoastPreservation(*map,coast,datumBefore-map->baseLevel_);
                const auto regionSurface=map->CaptureTerrainConnections();
                map->FinalTerrainAudit();
                const auto& st = map->GetTerrainAuditStats();
                Check(st.cliffPartial == 0, "wet pipeline has no incomplete cliff footprints");
                Check(st.connectionHardErrors == 0, "every land/water cliff, transition and shore passes the complete native audit");
                CheckHeightRange(*map);
                map->PlanLandStructure();
                CheckHeightRange(*map);
                CheckCoastPreservation(*map,coast,datumBefore-map->baseLevel_,&regionSurface);
                const uint64_t hash = Fingerprint(*map);
                if (repeat == 0) first = hash;
                else Check(hash == first, "wet pipeline reproducible with both seeds fixed");
                std::printf("wet seed=%u theater=%d repeat=%d blocks=%d cliffs=%d partial=%d\n",
                            seed, theater, repeat, st.plateauBlocks, st.cliffCells, st.cliffPartial);
            }
        }
    }

    void HeightBudget()
    {
        for (int ground : { 0, 4, 8, 12 })
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42);
            map->baseLevel_ = ground;
            ForCells(*map, [&](MapCell* c, int, int) { c->Level = ground; });
            map->BuildCliffPlateaus();
            CheckHeightRange(*map);
            map->PlanLandStructure();
            CheckHeightRange(*map);
        }
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        const int x = map->size_.mapWidth, y = map->size_.mapHeight;
        MapCell* channel = map->GetCellAt(x, y);
        channel->Level = 4;
        channel->IsoTileTypeIndex = map->waterTileIndex_;
        ForCells(*map, [&](MapCell* c, int, int) { if (c != channel) c->Level = 8; });
        map->baseLevel_ = 8;
        map->NormalizeTerrainDatum();
        Check(channel->Level == 0 && map->baseLevel_ == 4, "canyon shift preserves four-level water-to-land drop");
        CheckHeightRange(*map);
        const uint64_t first = Fingerprint(*map);
        map->NormalizeTerrainDatum();
        Check(first == Fingerprint(*map), "datum normalization is idempotent");
    }

    void OriginalCliffs()
    {
        std::set<uint64_t> layouts;
        for (uint32_t seed : {1u, 7u, 42u, 123u})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, seed);
            map->InitRegions();
            map->RebuildRegionBodies();
            map->NormalizeTerrainDatum();
            map->SmoothCliffShape();
            map->TrimUnwallableCliffRim();
            map->EnforceMaxLevelStep();
            int lowest = 100, highest = -1;
            ForCells(*map, [&](MapCell* c, int, int) {
                lowest = (std::min)(lowest, c->Level);
                highest = (std::max)(highest, c->Level);
            });
            Check(highest >= lowest + 4, "original region splitter produces cliffs without new massifs");
            map->ReseedRegions();
            map->ConnectRegions();
            int rampCells = 0;
            ForCells(*map, [&](MapCell* c, int, int) { if (map->IsBigRampPiece(c)) ++rampCells; });
            Check(rampCells > 0, "original region cliffs receive original ramp builders");
            map->FixCliffLevels();
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            map->ResolveTerrainSeams();
            Check(UnreachablePlateauCells(*map) == 0, "original large cliffs have routes to external low ground");
            CheckHeightRange(*map);
            layouts.insert(Fingerprint(*map));
            std::printf("original seed=%u min=%d max=%d ramp-end-cells=%d\n", seed, lowest, highest, rampCells);
        }
        Check(layouts.size() == 4, "original cliff layouts vary with seed");
    }

    void RegionPipeline()
    {
        std::set<int> openingCounts;
        std::set<int> usedWidths;
        for (uint32_t seed : { 1u, 7u, 42u, 123u, 2026u, 987654u })
        {
            auto map = std::make_unique<RandomMapGenerator>();
            LoadTheaterFixture(*map,0);
            Prepare(*map, seed);
            map->InitRegions();
            map->MakeRegions();
            map->FinalTerrainAudit();
            const auto& st = map->GetTerrainAuditStats();
            Check(st.plateauBlocks > 0 && st.highCells >= 800,
                  "region pipeline retains substantial elevated terrain including fused bases");
            int ramps = 0, openings = 0;
            ForCells(*map, [&](MapCell* c, int, int) {
                if (c->SlopeIndex >= 1 && c->SlopeIndex <= 4) ++ramps;
                const int piece = c->IsoTileTypeIndex - map->slopeSetPiecesIndex_;
                if (piece != 0 && piece != 2 && piece != 4 && piece != 7) return;
                const auto& attrs = map->tileCellAttrs_[c->IsoTileTypeIndex];
                const auto first = std::find_if(attrs.begin(), attrs.end(), [](const TileCellAttr& a) { return a.hasFrame; });
                if (first == attrs.end() || c->Height != first - attrs.begin()) return;
                ++openings;
                const int width = attrs[0].cellsInX;
                const int ax = static_cast<int16_t>(c->MapCoords & 0xffff) - c->Height % width;
                const int ay = static_cast<int>(static_cast<uint32_t>(c->MapCoords) >> 16) - c->Height / width;
                const int offsets[4] = {0,2,4,7};
                const int other[4] = {1,3,5,8};
                for (int d = 0; d < 4; ++d)
                {
                    if (piece != offsets[d]) continue;
                    for (int span : {8,10,12})
                    {
                        const int bx = ax + (d == 0 ? span - 2 : d == 2 ? span - 2 : 0);
                        const int by = ay + (d == 1 ? -span + 2 : d == 3 ? span - 2 : 0);
                        const auto& endAttrs = map->tileCellAttrs_[map->slopeSetPiecesIndex_ + other[d]];
                        for (size_t sub = 0; sub < endAttrs.size(); ++sub)
                        {
                            if (!endAttrs[sub].hasFrame) continue;
                            const int ew = endAttrs[sub].cellsInX;
                            const MapCell* end = map->GetCellAt(bx + static_cast<int>(sub) % ew, by + static_cast<int>(sub) / ew);
                            if (end && end->IsoTileTypeIndex == map->slopeSetPiecesIndex_ + other[d]
                                && end->Height == static_cast<int>(sub)) usedWidths.insert(span - 5);
                            break;
                        }
                    }
                }
            });
            openingCounts.insert(openings);
            Check(openings >= 4 && openings * 16 <= st.cliffContourEdges,
                  "region pipeline ramp density respects actual cliff length");
            const int unreachable = UnreachablePlateauCells(*map);
            if(unreachable>0) {
                WriteConnectionState(*map,"MapGenerator/Release/TrailRhythmBridgeCliffQA/region-"+std::to_string(seed)+".state");
                const auto out=std::filesystem::path("MapGenerator/Tests/Fixtures/WideContours");std::filesystem::create_directories(out);
                const auto file=out/(std::to_string(seed)+"-regions.state");
                if(!std::filesystem::exists(file))WriteConnectionState(*map,file);
            }
            Check(unreachable == 0, "every plateau top has an outward path to base ground");
            Check(st.cliffPartial == 0, "open pipeline has no incomplete cliff footprints");
            CheckHeightRange(*map);
            struct SavedRamp { MapCell* cell; int level, tile, height, slope; };
            std::vector<SavedRamp> saved;
            ForCells(*map, [&](MapCell* c, int, int) {
                if (map->IsBigRampPiece(c))
                    saved.push_back({c, c->Level, c->IsoTileTypeIndex, c->Height, c->SlopeIndex});
            });
            struct Seam { MapCell* a; MapCell* b; int a0, a1, b0, b1; };
            std::vector<Seam> seams;
            ForCells(*map, [&](MapCell* c, int x, int y) {
                if (!map->IsBigRampPiece(c)) return;
                const auto* attr = map->TileCellAttrAt(c->IsoTileTypeIndex, c->Height);
                if (!attr || attr->terrainType != 13) return;
                const int dx[4] = {1,0,-1,0}, dy[4] = {0,1,0,-1};
                const int a[4][2] = {{1,2},{3,2},{0,3},{0,1}};
                const int b[4][2] = {{0,3},{0,1},{1,2},{3,2}};
                for (int d = 0; d < 4; ++d)
                {
                    MapCell* n = map->GetCellAt(x + dx[d], y + dy[d]);
                    if (!n || map->IsBigRampPiece(n) || !map->IsMorphableTile(n->IsoTileTypeIndex)) continue;
                    if (CornerHeight(c, a[d][0]) == CornerHeight(n, b[d][0])
                        && CornerHeight(c, a[d][1]) == CornerHeight(n, b[d][1]))
                        seams.push_back({c, n, a[d][0], a[d][1], b[d][0], b[d][1]});
                }
            });
            map->PlanLandStructure();
            CheckHeightRange(*map);
            for (const Seam& seam : seams)
                Check(CornerHeight(seam.a, seam.a0) == CornerHeight(seam.b, seam.b0)
                    && CornerHeight(seam.a, seam.a1) == CornerHeight(seam.b, seam.b1),
                    "full hill pipeline preserves both endpoints of every legal ramp seam");
            for (const SavedRamp& r : saved)
                Check(r.cell->Level == r.level && r.cell->IsoTileTypeIndex == r.tile
                    && r.cell->Height == r.height && r.cell->SlopeIndex == r.slope,
                    "full hill stage preserves every carved ramp cell");
            std::printf("pipeline seed=%u blocks=%d openings=%d slope-cells=%d cliffs=%d unreachable=%d\n",
                        seed, st.plateauBlocks, openings, ramps, st.cliffCells, unreachable);
        }
        Check(openingCounts.size() > 1, "different seeds vary the number of ramp openings");
        Check(usedWidths.size() == 3, "generated maps use all three legal ramp widths");
    }
};

int wmain(int argc, wchar_t** argv)
{
    if (argc != 3)
        return 2;
    setvbuf(stdout,nullptr,_IONBF,0);
    RandomMapGenerator::s_connectionCheckFailures=0;
    struct ConnectionProofExit {~ConnectionProofExit(){if(RandomMapGenerator::s_connectionCheckFailures){std::printf("FAIL: %d incremental/full-map validation mismatches\n",RandomMapGenerator::s_connectionCheckFailures);std::exit(3);}}} proofExit;
    TerrainTests::rampDir = argv[2];
    RandomMapGenerator::s_gameIniDir = argv[1];
    RandomMapGenerator::s_bUseHostData = true;
    TerrainTests tests;
    char filter[8192] = {};
    if(GetEnvironmentVariableA("RMG_TEST_CASE",filter,sizeof(filter))>=sizeof(filter))return 2;
    if(std::string(filter).find("autonomous-sweep")==0)TerrainTests::roadDensity=0;
    // Preserve the original diagnostic entry point for archived bend probes.
    if (std::string(filter) == "valley-long-probe") {
        tests.LongBentValley();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "cliff-height-capture-state") {tests.CliffHeightFeedback();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="wide-counterexamples") {tests.WideContourCounterexamples();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="region-pipeline") {tests.RegionPipeline();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="trail-maps") {tests.DirtRoadMaps();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="road-published-capture") {tests.PublishedRoadHillInput(true);std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="local-details") {tests.LocalCliffMotifs();tests.WoodBridgeLandingReplay();tests.DirtRoadNeighborhoods();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="wood-water-maps") {tests.WoodBridgeWaterMaps();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="wood-bridges") {tests.WoodBridgeReference();tests.WoodBridgeTerminalReplay();tests.WoodBridgeNaturalMaps();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="road-network") {tests.DirtRoadReference();tests.DirtRoadJunctions();tests.DirtRoadSlopes();tests.DirtRoadBorder();tests.DirtRoadNetworkRelief();tests.DirtRoadSparseCorner();tests.PublishedRoadHillReplay();tests.OrganicHillConstraints();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="trails-contours-ore") {tests.DirtRoadReference();tests.DirtRoadSlopes();tests.DirtRoadBorder();tests.OrePillarInteriors();tests.WideContoursAndLakes();tests.ContourPathControls();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter)=="replay-state") {tests.ReplayStateDiagnostic();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter).find("autonomous-sweep")==0) {
        const std::string value=filter;
        if(value=="autonomous-sweep")for(int batch=0;batch<6;++batch)tests.AutonomousTerrainSweep(batch);
        else {
            const std::string prefix="autonomous-sweep-";char* end=nullptr;
            const long batch=std::strtol(value.c_str()+prefix.size(),&end,10);
            if(value.compare(0,prefix.size(),prefix)!=0 || !end || end==value.c_str()+prefix.size() || *end || batch<0 || batch>1000000){std::printf("Invalid exploration batch\n");return 2;}
            tests.AutonomousTerrainSweep(static_cast<int>(batch));
        }
        std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;
    }    if (std::string(filter) == "ramp-continuation-feedback") {tests.RampContinuationFeedback();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "shore-land") {tests.ShoreLandSideFeedback();tests.ShoreLandWaterIntegrity();tests.VegetationDensity();tests.VegetationSpecies();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "shore38347937") {tests.ShoreLAT38347937();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "shore3637062-capture") {tests.Shore3637062Capture();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "vegetation") {tests.VegetationDensity();tests.VegetationOrdinarySlopes();tests.VegetationSpecies();tests.VegetationFinalMaps();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "zero-density") {tests.ZeroDensityControls();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "connectivity") {tests.ConnectivitySweep();tests.ZeroDensityControls();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "ramp-latency-feedback") {tests.RampLatencyFeedback();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "cliff-height-frozen") {tests.FrozenCliffHeightLayout();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "cliff-height-feedback") {tests.FrozenCliffHeightLayout();tests.CliffHeightFeedback();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "ramp-last-regressions") {tests.SparseBackCornerClearance();tests.WaterfallFlexibleCliffStarts();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "ramp-clearance") {tests.RampTerminalClearance();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "ramp-gate") {tests.ActualRampJoins();tests.ConnectedStripMerging();tests.LargeShoreReference();tests.UnifiedConnectionConstraints();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "ramp-feedback") {tests.RampJoinFeedback();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "historical-seam") {tests.HistoricalStraightRampSeam();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures ? 1 : 0;}
    if (std::string(filter) == "next-regressions")
    {
        tests.HistoricalStraightRampSeam();tests.RampCornerReference();tests.MissingRampCapReference();tests.Plateaus();tests.RegionPipeline();tests.RecentCliffSeeds();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "run-geometry") {tests.StraightContourRefinement();tests.MixedCliffRunGeometry();tests.RampFootprintTopology();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "ramp-caps") {tests.RampCornerReference();tests.MissingRampCapReference();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "spacing-bridge") {tests.IslandSpacingAndBridgeEnds();tests.BridgeTravelBenefit();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "waterfall-topology-suite") {tests.WaterfallTopologyFeedback();tests.WaterfallFlexibleCliffStarts();tests.FrozenWaterfallJoins();tests.NaturalWaterfallReference();tests.WaterfallReference();tests.WaterfallDeltaReference();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "connection-rules") {tests.ApprovedConnectionCatalogue();tests.UnifiedConnectionConstraints();tests.EditorConnectionRules();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "ordinary-turn") {tests.EditorConnectionRules();tests.OrdinaryTurnReference();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "geometry-references") {tests.EditorConnectionRules();tests.OrdinaryTurnReference();tests.BackRampCornerOwnership();tests.SparseBackCornerReference();tests.OrdinaryFillerLoopReference();tests.WaterfallSideReference();tests.SparseBackCornerClearance();tests.NarrowPlateauMerge();tests.BigRampDiagonalFacade();tests.WaterfallWaterRandomness();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "terrain-geometry") {tests.TerrainGeometryFeedback();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "waterfall-flexible") {tests.WaterfallFlexibleCliffStarts();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "waterfall-topology") {tests.WaterfallTopologyFeedback();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "waterfall-joins") {tests.FrozenWaterfallJoins();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "natural-waterfalls") {tests.NaturalWaterfallReference();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "shore-hill-frozen") {tests.CoastHillProtectionReference();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "waterfalls") {tests.BeachLATReference();tests.WaterfallReference();tests.WaterfallDeltaReference();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "coast-feedback") {tests.CoastFeedbackReference();tests.CoastHillProtectionReference();tests.ConnectedStripMerging();tests.ArtVarietyReference();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "large-shore") {tests.LargeShoreReference();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "art-variety") {tests.ArtVarietyReference();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "frozen-runs") {tests.FrozenCliffRuns();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "feedback-next")
    {
        tests.CurrentFeedback();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "organic-constraints") {tests.OrganicHillConstraints();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "organic-hills") {tests.OrganicHillsSamples();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "natural-relief") {tests.NaturalReliefControls();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "river-network") {tests.LegacyWaterControls();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "cliff-rectangle-preview") {tests.NaturalCliffRectanglePreview();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "cliff-silhouette") {tests.CliffContourSilhouettes();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "slope-controls") {tests.SlopeDensityControls();tests.ContourPathControls();tests.StraightContourRefinement();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "editor-controls") {tests.EditorControlFinalMaps();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "micro-balance") {tests.MicroPlateauBalance();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "micro-freedom")
    {
        tests.MicroReferenceConnections();tests.MicroFreedom();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "review-fixes")
    {
        tests.RampCornerReference();tests.NaturalMicroCliffs();tests.MicroFreedom();tests.BridgeTravelBenefit();
        tests.DecorativeTerrain();tests.MicroTerrainRegressions();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "historical-cliffs")
    {
        tests.HistoricalOverlapInput();
        tests.HistoricalLongCliffInput();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "water-quota")
    {
        tests.WaterQuota();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "directional-cliffs")
    {
        tests.CliffDirectionRegressions();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "recent-cliffs")
    {
        tests.HistoricalOverlapInput();
        tests.HistoricalLongCliffInput();
        tests.RecentCliffSeeds();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "decorations")
    {
        tests.DecorativeTerrain();
        tests.MicroTerrainRegressions();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "reported-cliffs")
    {
        tests.RiverbankShapePlanning();
        tests.ReportedCliffSeeds();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "coastal-performance")
    {
        tests.CoastalPerformance();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter)=="DirectionWindowReview") {
        tests.DirectionWindowReview();
        std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);
        return TerrainTests::failures?1:0;
    }
    if (std::string(filter) == "cliff-performance")
    {
        tests.CornerFootClassification();
        tests.CornerRampTopSeams();
        tests.SurvivingCliffColumns();
        tests.CliffPerformance();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "terrain-variety")
    {
        tests.TerrainVariety();
        tests.IndependentTerraces();
        tests.BasinAccess();
        tests.CoastClearance();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "ramp-cliff-direction")
    {
        tests.SurvivingCliffColumns();
        tests.RampCliffDirection();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "coast-preservation") {tests.CoastClearance();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "coast-probe") {tests.CoastReachProbe();std::printf("Terrain tests: %d failure(s)\n",TerrainTests::failures);return TerrainTests::failures?1:0;}
    if (std::string(filter) == "coast-clearance")
    {
        tests.InitialCliffLayout();
        tests.PlateauWidth();
        tests.CliffFootOverlap();
        tests.CoastClearance();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "initial-integration")
    {
        tests.Plateaus();
        tests.CliffDensityAndScale();
        tests.OriginalCliffs();
        tests.RegionPipeline();
        tests.InitialCliffLayout();
        tests.PlateauWidth();
        tests.CoastClearance();
        tests.WaterPipeline();
        tests.HeightBudget();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    char shardText[32]={};GetEnvironmentVariableA("RMG_TEST_SHARD",shardText,sizeof(shardText));
    int shard=0,shards=1,caseIndex=0,executed=0;
    const bool namedCase=filter[0] && std::string(filter)!="cliffs";
    std::vector<std::string> selected;
    if(namedCase) {
        std::string list=filter;size_t begin=0;
        do {
            const auto end=list.find(',',begin);const auto name=list.substr(begin,end-begin);
            if(name.empty()){std::printf("Empty terrain case in: %s\n",filter);return 2;}
            selected.push_back(name);if(end==std::string::npos)break;begin=end+1;
        }while(true);
    }
    std::set<std::string> matched;
    if(shardText[0] && (sscanf_s(shardText,"%d/%d",&shard,&shards)!=2 || shards<1 || shard<0 || shard>=shards))return 2;
    const auto run=[&](void(TerrainTests::*test)(),const char*name) {
        const bool onShard=caseIndex++%shards==shard;
        if(namedCase && std::find(selected.begin(),selected.end(),name)==selected.end())return;
        matched.insert(name);if(!onShard)return;
        const std::string caseName=name;
        TerrainTests::roadDensity=caseName.find("Road")!=std::string::npos || caseName.find("Trail")!=std::string::npos || caseName.find("Bridge")!=std::string::npos?70:0;
        ++executed;
        const auto start=GetTickCount64();std::printf("CASE START %s shard=%d/%d\n",name,shard,shards);
        (tests.*test)();std::printf("CASE END %s ms=%llu\n",name,GetTickCount64()-start);
    };
    run(&TerrainTests::ShoreLandSideFeedback,"ShoreLandSideFeedback");
    run(&TerrainTests::ShoreLandWaterIntegrity,"ShoreLandWaterIntegrity");
    run(&TerrainTests::VegetationDensity,"VegetationDensity");
    run(&TerrainTests::VegetationOrdinarySlopes,"VegetationOrdinarySlopes");
    run(&TerrainTests::ShoreLAT38347937,"ShoreLAT38347937");
    run(&TerrainTests::VegetationSpecies,"VegetationSpecies");
    run(&TerrainTests::VegetationFinalMaps,"VegetationFinalMaps");
    run(&TerrainTests::ConnectivitySweep,"ConnectivitySweep");
    run(&TerrainTests::ZeroDensityControls,"ZeroDensityControls");
    run(&TerrainTests::AutonomousSweepA,"AutonomousSweepA");
    run(&TerrainTests::AutonomousSweepB,"AutonomousSweepB");
    run(&TerrainTests::AutonomousSweepC,"AutonomousSweepC");
    run(&TerrainTests::AutonomousSweepD,"AutonomousSweepD");
    run(&TerrainTests::AutonomousSweepE,"AutonomousSweepE");
    run(&TerrainTests::AutonomousSweepF,"AutonomousSweepF");
    run(&TerrainTests::RampLatencyFeedback,"RampLatencyFeedback");
    run(&TerrainTests::RampContinuationFeedback,"RampContinuationFeedback");
    run(&TerrainTests::FrozenCliffHeightLayout,"FrozenCliffHeightLayout");
    run(&TerrainTests::CliffHeightFeedback,"CliffHeightFeedback");
    run(&TerrainTests::RampTerminalClearance,"RampTerminalClearance");
    run(&TerrainTests::RampJoinFeedback,"RampJoinFeedback");
    run(&TerrainTests::HistoricalRampPairs,"HistoricalRampPairs");
    run(&TerrainTests::HandPlacedRampTreads,"HandPlacedRampTreads");
    run(&TerrainTests::WindingCliffRampTreads,"WindingCliffRampTreads");
    run(&TerrainTests::OrderedContourPlan,"OrderedContourPlan");
    run(&TerrainTests::SharedContourReachability,"SharedContourReachability");
    run(&TerrainTests::DryRampTerminalFoundation,"DryRampTerminalFoundation");
    run(&TerrainTests::PavedRampContourHandoff,"PavedRampContourHandoff");
    run(&TerrainTests::PavedRampOffsetReturn,"PavedRampOffsetReturn");
    run(&TerrainTests::RaisedWalkingRampSocket,"RaisedWalkingRampSocket");
    run(&TerrainTests::NativeRampApproachFootprint,"NativeRampApproachFootprint");
    run(&TerrainTests::HighwayCliffFootHandoff,"HighwayCliffFootHandoff");
    run(&TerrainTests::HighwayBridgeViewHandoff,"HighwayBridgeViewHandoff");
    run(&TerrainTests::NativeCliffRampSpacingAndTreads,"NativeCliffRampSpacingAndTreads");
    run(&TerrainTests::PendingNativeCliffRampSpacing,"PendingNativeCliffRampSpacing");
    run(&TerrainTests::PendingAttachedCliffRampSpacing,"PendingAttachedCliffRampSpacing");
    run(&TerrainTests::CombinedHighwayRampSpacing,"CombinedHighwayRampSpacing");
    run(&TerrainTests::WaterShoreDirectionLimit,"WaterShoreDirectionLimit");
    run(&TerrainTests::ShoreStampIsAtomic,"ShoreStampIsAtomic");
    run(&TerrainTests::ShoreDirectionClippedEnd,"ShoreDirectionClippedEnd");
    run(&TerrainTests::CliffDirectionLimit,"CliffDirectionLimit");
    run(&TerrainTests::HistoricalStraightRampSeam,"HistoricalStraightRampSeam");run(&TerrainTests::RampCornerReference,"RampCornerReference");run(&TerrainTests::MissingRampCapReference,"MissingRampCapReference");run(&TerrainTests::MixedCliffRunGeometry,"MixedCliffRunGeometry");run(&TerrainTests::RampFootprintTopology,"RampFootprintTopology");run(&TerrainTests::FrozenCliffRuns,"FrozenCliffRuns");
    run(&TerrainTests::ArtVarietyReference,"ArtVarietyReference");
    run(&TerrainTests::FinishedCliffCornerMerging,"FinishedCliffCornerMerging");
    run(&TerrainTests::LandContentVisibility,"LandContentVisibility");
    run(&TerrainTests::LargeShoreReference,"LargeShoreReference");
    run(&TerrainTests::BeachLATReference,"BeachLATReference");
    run(&TerrainTests::WaterfallReference,"WaterfallReference");
    run(&TerrainTests::WideWaterfallDividers,"WideWaterfallDividers");
    run(&TerrainTests::FrozenWaterfallJoins,"FrozenWaterfallJoins");
    run(&TerrainTests::WaterfallTopologyFeedback,"WaterfallTopologyFeedback");
    run(&TerrainTests::OriginalWaterfallFootRole,"OriginalWaterfallFootRole");
    run(&TerrainTests::WaterfallRampPorts,"WaterfallRampPorts");
    run(&TerrainTests::TerrainGeometryFeedback,"TerrainGeometryFeedback");
    run(&TerrainTests::ApprovedConnectionCatalogue,"ApprovedConnectionCatalogue");
    run(&TerrainTests::UnifiedConnectionConstraints,"UnifiedConnectionConstraints");
    run(&TerrainTests::MacroTerrainLengthSensitivity,"MacroTerrainLengthSensitivity");
    run(&TerrainTests::AuditStorageBoundaries,"AuditStorageBoundaries");
    run(&TerrainTests::OrdinarySlopeWaterEdges,"OrdinarySlopeWaterEdges");
    run(&TerrainTests::EditorConnectionRules,"EditorConnectionRules");
    run(&TerrainTests::OrdinaryTurnReference,"OrdinaryTurnReference");
    run(&TerrainTests::BackRampCornerOwnership,"BackRampCornerOwnership");
    run(&TerrainTests::SparseBackCornerReference,"SparseBackCornerReference");
    run(&TerrainTests::OrdinaryFillerLoopReference,"OrdinaryFillerLoopReference");
    run(&TerrainTests::WaterfallSideReference,"WaterfallSideReference");
    run(&TerrainTests::SparseBackCornerClearance,"SparseBackCornerClearance");
    run(&TerrainTests::NarrowPlateauMerge,"NarrowPlateauMerge");
    run(&TerrainTests::BigRampDiagonalFacade,"BigRampDiagonalFacade");
    run(&TerrainTests::WaterfallWaterRandomness,"WaterfallWaterRandomness");
    run(&TerrainTests::WaterReefSpacing,"WaterReefSpacing");
    run(&TerrainTests::WaterfallFlexibleCliffStarts,"WaterfallFlexibleCliffStarts");
    run(&TerrainTests::WaterfallDeltaReference,"WaterfallDeltaReference");
    run(&TerrainTests::NaturalWaterfallReference,"NaturalWaterfallReference");
    run(&TerrainTests::RiverFallChain,"RiverFallChain");
    run(&TerrainTests::RiverFallMixedDirections,"RiverFallMixedDirections");
    run(&TerrainTests::RiverFallBridge,"RiverFallBridge");
    run(&TerrainTests::CoastFeedbackReference,"CoastFeedbackReference");
    run(&TerrainTests::CoastHillProtectionReference,"CoastHillProtectionReference");
    run(&TerrainTests::ConnectedStripMerging,"ConnectedStripMerging");
    run(&TerrainTests::EarlyContourPlan,"EarlyContourPlan");
    run(&TerrainTests::LongCliffRoutes,"LongCliffRoutes");
    run(&TerrainTests::StraightContourRefinement,"StraightContourRefinement");
    run(&TerrainTests::MicroReferenceConnections,"MicroReferenceConnections");run(&TerrainTests::MicroFreedom,"MicroFreedom");
    run(&TerrainTests::OrganicHillsSamples,"OrganicHillsSamples");
    run(&TerrainTests::OrganicHillConstraints,"OrganicHillConstraints");
    run(&TerrainTests::SlopeDensityControls,"SlopeDensityControls");
    run(&TerrainTests::ContourPathControls,"ContourPathControls");
    run(&TerrainTests::LocalCliffMotifs,"LocalCliffMotifs");
    run(&TerrainTests::WoodBridgeLandingReplay,"WoodBridgeLandingReplay");
    run(&TerrainTests::WoodBridgeReference,"WoodBridgeReference");
    run(&TerrainTests::WaterCliffReference,"WaterCliffReference");
    run(&TerrainTests::MultiplayerHouseIdentifiers,"MultiplayerHouseIdentifiers");
    run(&TerrainTests::PlannedStartingAreas,"PlannedStartingAreas");
    run(&TerrainTests::StartingIslandDistribution,"StartingIslandDistribution");
    run(&TerrainTests::TeamIslandChannelPlacement,"TeamIslandChannelPlacement");
    run(&TerrainTests::PrimaryIslandSeaMargins,"PrimaryIslandSeaMargins");
    run(&TerrainTests::PrimaryIslandRiverFootprint,"PrimaryIslandRiverFootprint");
    run(&TerrainTests::BoundaryRiverTributaries,"BoundaryRiverTributaries");
    run(&TerrainTests::TechBuildingBalance,"TechBuildingBalance");
    run(&TerrainTests::OffshoreTechDistance,"OffshoreTechDistance");
    run(&TerrainTests::NativeShoreSilhouette,"NativeShoreSilhouette");
    run(&TerrainTests::OffshoreIslandContent,"OffshoreIslandContent");
    run(&TerrainTests::OppositeCliffStarts,"OppositeCliffStarts");
    run(&TerrainTests::ArchipelagoEdgeSurvey,"ArchipelagoEdgeSurvey");
    run(&TerrainTests::CliffIslandAreaBalance,"CliffIslandAreaBalance");
    run(&TerrainTests::IslandBridgePolicies,"IslandBridgePolicies");
    run(&TerrainTests::SharedGenerationPipeline,"SharedGenerationPipeline");
    run(&TerrainTests::DryLandRouteAnchors,"DryLandRouteAnchors");
    run(&TerrainTests::WetInlandStartingRoutes,"WetInlandStartingRoutes");
    run(&TerrainTests::RegionPlanningLifetime,"RegionPlanningLifetime");
    run(&TerrainTests::WaterCliffPlateauJunction,"WaterCliffPlateauJunction");
    run(&TerrainTests::WaterCliffSeaCoastReplay,"WaterCliffSeaCoastReplay");
    run(&TerrainTests::WaterCliffSeaLayouts,"WaterCliffSeaLayouts");
    run(&TerrainTests::SeaShoreBoundaryReplay,"SeaShoreBoundaryReplay");
    run(&TerrainTests::WaterCliffZeroConnectivity,"WaterCliffZeroConnectivity");
    run(&TerrainTests::WaterCliffIslands,"WaterCliffIslands");
    run(&TerrainTests::IslandShoreGap,"IslandShoreGap");
    run(&TerrainTests::IslandSlopeFrozenReplay,"IslandSlopeFrozenReplay");
    run(&TerrainTests::NativeIslandOrientations,"NativeIslandOrientations");
    run(&TerrainTests::StartingCliffExitLayout,"StartingCliffExitLayout");
    run(&TerrainTests::WaterCliffWoodBridges,"WaterCliffWoodBridges");
    run(&TerrainTests::WaterCliffWoodSpan,"WaterCliffWoodSpan");
    run(&TerrainTests::WaterCliffValleyBridge,"WaterCliffValleyBridge");
    run(&TerrainTests::WaterCliffMaps,"WaterCliffMaps");
    run(&TerrainTests::WaterCliffNaturalCoast,"WaterCliffNaturalCoast");
    run(&TerrainTests::WaterCliffHighWater,"WaterCliffHighWater");
    run(&TerrainTests::WaterCliffFrozenCoast,"WaterCliffFrozenCoast");
    run(&TerrainTests::WaterCliffCoastReplay,"WaterCliffCoastReplay");
    run(&TerrainTests::RoadGenerationBenchmark,"RoadGenerationBenchmark");
    run(&TerrainTests::CoastalFeedback216004203,"CoastalFeedback216004203");
    run(&TerrainTests::CoastalBackshore216004203,"CoastalBackshore216004203");
    run(&TerrainTests::ShoreBeachBackWall0031,"ShoreBeachBackWall0031");
    run(&TerrainTests::CoastalArtifacts220227671,"CoastalArtifacts220227671");
    run(&TerrainTests::RaisedCliffPocket264919312,"RaisedCliffPocket264919312");
    run(&TerrainTests::EccentricTerraces,"EccentricTerraces");
    run(&TerrainTests::InlandTerraceAreaChoices,"InlandTerraceAreaChoices");
    run(&TerrainTests::LowlandReliefBudget,"LowlandReliefBudget");
    run(&TerrainTests::CoastalFloorDecoration,"CoastalFloorDecoration");
    run(&TerrainTests::WaterGroundResidue265218171,"WaterGroundResidue265218171");
    run(&TerrainTests::WaterGroundResidueIslandControl,"WaterGroundResidueIslandControl");
    run(&TerrainTests::DirectionIsland271061750,"DirectionIsland271061750");
    run(&TerrainTests::MicroEdgeDecorations,"MicroEdgeDecorations");
    run(&TerrainTests::BackfaceWalkability,"BackfaceWalkability");
    run(&TerrainTests::RiverShoreStyleBudget,"RiverShoreStyleBudget");
    run(&TerrainTests::ShoreCliffPolish,"ShoreCliffPolish");
    if(std::string(filter).find("NativeCliffFrozenStyle")!=std::string::npos)run(&TerrainTests::NativeCliffFrozenStyle,"NativeCliffFrozenStyle");
    run(&TerrainTests::WaterBridgeBankOpportunities,"WaterBridgeBankOpportunities");
    run(&TerrainTests::ShoreArtifactFeedback,"ShoreArtifactFeedback");
    run(&TerrainTests::InlandCliffShoreFeedback,"InlandCliffShoreFeedback");
    run(&TerrainTests::NativeStripCompaction,"NativeStripCompaction");
    run(&TerrainTests::NativeDirectionDiversity,"NativeDirectionDiversity");
    run(&TerrainTests::NativeWaterBridgeCrossings,"NativeWaterBridgeCrossings");
    run(&TerrainTests::EarlyNativeCliffDiversity,"EarlyNativeCliffDiversity");
    run(&TerrainTests::LongWadingRiverBank,"LongWadingRiverBank");
    run(&TerrainTests::BackedRiverShoreSplice,"BackedRiverShoreSplice");
    run(&TerrainTests::LongBentValley,"LongBentValley");
    run(&TerrainTests::FrozenRiverCliffPlateauFusion,"FrozenRiverCliffPlateauFusion");
    run(&TerrainTests::FrozenRiverBendSections,"FrozenRiverBendSections");
    run(&TerrainTests::FrozenValleyShoulders,"FrozenValleyShoulders");
    run(&TerrainTests::WaterCliffToeResidue,"WaterCliffToeResidue");
    run(&TerrainTests::UnseamedWaterCliffPocket,"UnseamedWaterCliffPocket");
    run(&TerrainTests::DirectionStyleMetric,"DirectionStyleMetric");
    run(&TerrainTests::ContourDirectionStyle,"ContourDirectionStyle");
    run(&TerrainTests::ShoreIsland251179750,"ShoreIsland251179750");
    run(&TerrainTests::WaterCliffStrip251179750,"WaterCliffStrip251179750");
    run(&TerrainTests::WaterCliffRampIsland220,"WaterCliffRampIsland220");
    run(&TerrainTests::WaterCliffRampIsland251,"WaterCliffRampIsland251");
    run(&TerrainTests::WaterCliffIslandSurface251,"WaterCliffIslandSurface251");
    run(&TerrainTests::WoodBridgeNaturalMaps,"WoodBridgeNaturalMaps");
    run(&TerrainTests::WoodBridgeWaterMaps,"WoodBridgeWaterMaps");
    run(&TerrainTests::WoodBridgeTerminalReplay,"WoodBridgeTerminalReplay");
    run(&TerrainTests::DirtRoadReference,"DirtRoadReference");
    run(&TerrainTests::HighwayBridgeAprons,"HighwayBridgeAprons");
    run(&TerrainTests::HighwayEndJunctions,"HighwayEndJunctions");
    run(&TerrainTests::CentralHighwayConstruction,"CentralHighwayConstruction");
    run(&TerrainTests::DecorativeElevatedBridge,"DecorativeElevatedBridge");
    run(&TerrainTests::DryHighwayRelay,"DryHighwayRelay");
    run(&TerrainTests::HighwayViaductFromFlatGround,"HighwayViaductFromFlatGround");
    run(&TerrainTests::DryHighwayValleyChoice,"DryHighwayValleyChoice");
    run(&TerrainTests::WideDryHighwayValleyChoice,"WideDryHighwayValleyChoice");
    run(&TerrainTests::HighwayBridgeMapExit,"HighwayBridgeMapExit");
    run(&TerrainTests::HighwayScenicPierVariants,"HighwayScenicPierVariants");
    run(&TerrainTests::RegionalTerrainPublication,"RegionalTerrainPublication");
    run(&TerrainTests::FrozenHighwayPavement,"FrozenHighwayPavement");
    run(&TerrainTests::HighwayCoastMapExit,"HighwayCoastMapExit");
    run(&TerrainTests::PavedLowBridgeTravelBenefit,"PavedLowBridgeTravelBenefit");
    run(&TerrainTests::LowWoodBridgeBenefitAfterPaving,"LowWoodBridgeBenefitAfterPaving");
    run(&TerrainTests::HighwayTurnSpacing,"HighwayTurnSpacing");
    run(&TerrainTests::NearbyHighwayEnds,"NearbyHighwayEnds");
    run(&TerrainTests::HighwayCrestSpacing,"HighwayCrestSpacing");
    run(&TerrainTests::HighwayMapPartition,"HighwayMapPartition");
    run(&TerrainTests::DirtRoadJunctions,"DirtRoadJunctions");
    run(&TerrainTests::DirtRoadNetworkRelief,"DirtRoadNetworkRelief");
    run(&TerrainTests::DirtRoadNeighborhoods,"DirtRoadNeighborhoods");
    run(&TerrainTests::DirtRoadSparseCorner,"DirtRoadSparseCorner");
    run(&TerrainTests::PublishedRoadHillReplay,"PublishedRoadHillReplay");
    run(&TerrainTests::DirtRoadSlopes,"DirtRoadSlopes");
    run(&TerrainTests::DirtRoadBorder,"DirtRoadBorder");
    run(&TerrainTests::DirtRoadMaps,"DirtRoadMaps");
    run(&TerrainTests::TrailRhythmFeedbackMaps,"TrailRhythmFeedbackMaps");
    run(&TerrainTests::BridgePassingRoadReplay,"BridgePassingRoadReplay");
    run(&TerrainTests::CliffBackfaceReturns,"CliffBackfaceReturns");
    run(&TerrainTests::DirtTrailRhythm,"DirtTrailRhythm");
    run(&TerrainTests::DirectBridgeRoadReference,"DirectBridgeRoadReference");
    run(&TerrainTests::HighWoodBridgeTravelBenefit,"HighWoodBridgeTravelBenefit");
    run(&TerrainTests::ShoreApronAndBridgeVisibility,"ShoreApronAndBridgeVisibility");
    run(&TerrainTests::BridgeRepairHutAccess,"BridgeRepairHutAccess");
    run(&TerrainTests::BridgeRepairHutPairing,"BridgeRepairHutPairing");
    run(&TerrainTests::RandomLowBridgeDamage,"RandomLowBridgeDamage");
    run(&TerrainTests::RandomHighBridgeDamage,"RandomHighBridgeDamage");
    run(&TerrainTests::UnbankedWaterPockets,"UnbankedWaterPockets");
    run(&TerrainTests::NestedCliffExitCounterexample,"NestedCliffExitCounterexample");
    run(&TerrainTests::BridgeLandingReliefReplay,"BridgeLandingReliefReplay");
    run(&TerrainTests::BridgeShoreFallbackReplay,"BridgeShoreFallbackReplay");
    run(&TerrainTests::OrePillarInteriors,"OrePillarInteriors");
    run(&TerrainTests::SurfaceDecorationControls,"SurfaceDecorationControls");
    run(&TerrainTests::HighBridgeObjectClearance,"HighBridgeObjectClearance");
    run(&TerrainTests::OreFieldUsesSettledGround,"OreFieldUsesSettledGround");
    run(&TerrainTests::SharedResourceApproachRefit,"SharedResourceApproachRefit");
    run(&TerrainTests::StartingMineralStyles,"StartingMineralStyles");
    run(&TerrainTests::WideContoursAndLakes,"WideContoursAndLakes");
    run(&TerrainTests::WideContourCounterexamples,"WideContourCounterexamples");
    run(&TerrainTests::EditorControlFinalMaps,"EditorControlFinalMaps");
    run(&TerrainTests::NaturalReliefControls,"NaturalReliefControls");
    run(&TerrainTests::LegacyWaterControls,"LegacyWaterControls");
    run(&TerrainTests::CliffContourSilhouettes,"CliffContourSilhouettes");
    run(&TerrainTests::MicroPlateauBalance,"MicroPlateauBalance");
    run(&TerrainTests::NaturalMicroCliffs,"NaturalMicroCliffs");
    run(&TerrainTests::BridgeTravelBenefit,"BridgeTravelBenefit");
    run(&TerrainTests::BridgeBankAreaThreshold,"BridgeBankAreaThreshold");
    run(&TerrainTests::IslandSpacingAndBridgeEnds,"IslandSpacingAndBridgeEnds");
    run(&TerrainTests::DecorativeTerrain,"DecorativeTerrain");
    run(&TerrainTests::MicroTerrainRegressions,"MicroTerrainRegressions");
    run(&TerrainTests::HistoricalOverlapInput,"HistoricalOverlapInput");
    run(&TerrainTests::HistoricalLongCliffInput,"HistoricalLongCliffInput");
    run(&TerrainTests::RecentCliffSeeds,"RecentCliffSeeds");run(&TerrainTests::CurrentFeedback,"CurrentFeedback");
    run(&TerrainTests::ActualRampJoins,"ActualRampJoins");
    run(&TerrainTests::RampWriteBounds,"RampWriteBounds");
    run(&TerrainTests::RampCornerMask,"RampCornerMask");
    run(&TerrainTests::FailedRampLeavesCliffs,"FailedRampLeavesCliffs");
    run(&TerrainTests::LongCliffCoverage,"LongCliffCoverage");
    run(&TerrainTests::StraightRamps,"StraightRamps");
    run(&TerrainTests::Plateaus,"Plateaus");
    run(&TerrainTests::CliffDensityAndScale,"CliffDensityAndScale");
    if (std::string(filter) != "cliffs")
        run(&TerrainTests::WaterQuota,"WaterQuota");
    run(&TerrainTests::InlandWaterBudget,"InlandWaterBudget");
    run(&TerrainTests::OriginalCliffs,"OriginalCliffs");
    run(&TerrainTests::RegionPipeline,"RegionPipeline");
    run(&TerrainTests::CoastCliffPlacement,"CoastCliffPlacement");
    run(&TerrainTests::CliffDirectionRegressions,"CliffDirectionRegressions");
    run(&TerrainTests::InitialCliffLayout,"InitialCliffLayout");
    run(&TerrainTests::PlateauWidth,"PlateauWidth");
    run(&TerrainTests::CliffFootOverlap,"CliffFootOverlap");
    run(&TerrainTests::CornerFootClassification,"CornerFootClassification");
    run(&TerrainTests::CornerRampTopSeams,"CornerRampTopSeams");
    run(&TerrainTests::SurvivingCliffColumns,"SurvivingCliffColumns");
    run(&TerrainTests::TerrainVariety,"TerrainVariety");
    run(&TerrainTests::IndependentTerraces,"IndependentTerraces");
    run(&TerrainTests::InlandRidgeProfiles,"InlandRidgeProfiles");
    run(&TerrainTests::NarrowCliffGapKeepsRampApron,"NarrowCliffGapKeepsRampApron");
    run(&TerrainTests::NestedTerraceClearance,"NestedTerraceClearance");
    run(&TerrainTests::CloseTerraceNativeSeams,"CloseTerraceNativeSeams");
    run(&TerrainTests::CliffTierFootprintPlanning,"CliffTierFootprintPlanning");
    run(&TerrainTests::BasinAccess,"BasinAccess");
    run(&TerrainTests::MajorPlateauBasins,"MajorPlateauBasins");
    run(&TerrainTests::LargePlateauPond,"LargePlateauPond");
    run(&TerrainTests::RiverbankShapePlanning,"RiverbankShapePlanning");
    run(&TerrainTests::ReportedCliffSeeds,"ReportedCliffSeeds");
    run(&TerrainTests::CoastClearance,"CoastClearance");
    run(&TerrainTests::WaterPipeline,"WaterPipeline");
    run(&TerrainTests::CoastPreservationRoles,"CoastPreservationRoles");
    run(&TerrainTests::CoastReachabilityRoles,"CoastReachabilityRoles");
    run(&TerrainTests::HeightBudget,"HeightBudget");
    run(&TerrainTests::AutonomousShoreOverlap,"AutonomousShoreOverlap");
    run(&TerrainTests::WoodBridgeWaterfallPorts,"WoodBridgeWaterfallPorts");
    for(const auto& name:selected)if(!matched.count(name)){std::printf("Unknown terrain case: %s\n",name.c_str());return 2;}
    std::printf("Terrain tests: %d failure(s), %d case(s)\n", TerrainTests::failures,executed);
    return TerrainTests::failures ? 1 : 0;
}
