// ============================================================================
// PreviewMaps.cpp - standalone preview driver for the RMG terrain generator.
//
// The adapter derives the same sliders and seeds as the editor. It installs
// local theater fixtures and observes the shared RandomMapGenerator::GenerateMap
// pipeline for timing and optional snapshots.
//
//
// Outputs per map:
//   <label>.state   WriteConnectionState-compatible dump (header + cells)
//   <label>.json    audit + statistics + tile-family ranges for the renderer
//   <label>-stageN-*.state  when --stages is given
//   <label>.yrm            when --save-map is given
//   <label>-rejected.state/.audit.json and optional .yrm on audit rejection
//
// Usage examples:
//   PreviewMaps.exe --seed 1001 --water 60 --out out --label demo
//   PreviewMaps.exe --batch cases.txt --out out --stages
//
// Batch file format: one map per line, each line is a whitespace-separated
// argument list with the same --options (no --batch inside a batch file).
// Lines starting with '#' and empty lines are ignored.
// ============================================================================

#include <windows.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cwchar>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "MapGen.h"
#include "MapGenConnectionAudit.h"
#include "MapGenConnections.h"

namespace fs = std::filesystem;

// ---------------------------------------------------------------------------
// The generator's private section already declares `friend struct
// TerrainConnectionTool;` (MapGen.h), the adapter the command-line connection
// checker uses. Declaring it here grants this driver access to the internal
// counters (planned river/lake counts) and the theater tile-family bases
// without touching the generator sources.
// ---------------------------------------------------------------------------
struct TerrainConnectionTool
{
    // Byte-for-byte the same layout TerrainTests::WriteConnectionState writes.
    static bool WriteConnectionState(const RandomMapGenerator& map, const fs::path& file)
    {
        const auto scene = map.CaptureTerrainConnections();
        std::ofstream out(file);
        if (!out)
            return false;
        out << map.size_.mapWidth << ' ' << map.size_.mapHeight << ' ' << map.baseLevel_ << '\n';
        for (const auto& entry : scene.cells)
        {
            const auto& c = entry.second;
            const auto& xy = entry.first;
            const int mark = xy.first + map.size_.workSide * xy.second;
            out << xy.first << ' ' << xy.second << ' ' << c.tile << ' ' << c.sub << ' '
                << c.level << ' ' << c.ramp << ' ' << c.locked << ' '
                << (map.decorativeTerrain_.empty() ? 0 : int(map.decorativeTerrain_[mark]))
                << ' ' << c.overlay << ' ' << c.overlayData << '\n';
        }
        return static_cast<bool>(out);
    }

    static int PlannedRiverPaths(const RandomMapGenerator& map) { return map.plannedRiverPaths_; }
    static int PlannedLakes(const RandomMapGenerator& map) { return map.plannedLakes_; }
    static int WaterTileIndex(const RandomMapGenerator& map) { return map.waterTileIndex_; }
    static int ShorePieces(const RandomMapGenerator& map) { return map.shorePieces_; }
    static int CliffBase(const RandomMapGenerator& map) { return map.shoreTileIndex_; }
    static int WaterCliffsBase(const RandomMapGenerator& map) { return map.waterCliffsIndex_; }
    static int CliffRampsBase(const RandomMapGenerator& map) { return map.cliffRampsIndex_; }
    static int SlopeSetPiecesBase(const RandomMapGenerator& map) { return map.slopeSetPiecesIndex_; }
    static int RampBase(const RandomMapGenerator& map) { return map.rampBaseIndex_; }
    static int WaterfallBase(const RandomMapGenerator& map, int family) { return map.waterFamily4Base_[family]; }
    static int GreenTile(const RandomMapGenerator& map) { return map.greenTileIndex_; }
    static int ClearToGreenLat(const RandomMapGenerator& map) { return map.clearToGreenLatIndex_; }
    static int ClearToRoughLat(const RandomMapGenerator& map) { return map.clearToRoughLatIndex_; }
    static int ClearToSandLat(const RandomMapGenerator& map) { return map.clearToSandLatIndex_; }
    static int ClearToPaveLat(const RandomMapGenerator& map) { return map.clearToPaveLatIndex_; }
    static int BridgeSet(const RandomMapGenerator& map) { return map.bridgeSetIndex_; }
    static int WoodBridgeSet(const RandomMapGenerator& map) { return map.woodBridgeSetIndex_; }
    static int WaterCaves(const RandomMapGenerator& map) { return map.waterCavesIndex_; }
    static int DestroyableCliffs(const RandomMapGenerator& map) { return map.destroyableCliffsIndex_; }
    static int HeightBase(const RandomMapGenerator& map) { return map.heightBaseIndex_; }
    static int ClearTile(const RandomMapGenerator& map) { return map.clearTileIndex_; }
    static int RoughTile(const RandomMapGenerator& map) { return map.roughTileIndex_; }
    static int SandTile(const RandomMapGenerator& map) { return map.sandTileIndex_; }
    static int SlopeSetPieces2(const RandomMapGenerator& map) { return map.slopeSetPieces2Index_; }
    static int MapWidth(const RandomMapGenerator& map) { return map.size_.mapWidth; }
    static int MapHeight(const RandomMapGenerator& map) { return map.size_.mapHeight; }
    static int VisibleWidth(const RandomMapGenerator& map) { return map.size_.width; }
    static int VisibleHeight(const RandomMapGenerator& map) { return map.size_.height; }
    static int CellCount(const RandomMapGenerator& map) { return map.cellCount_; }
    static int BaseLevel(const RandomMapGenerator& map) { return map.baseLevel_; }
};

namespace
{
    constexpr int kDefaultWidth = 80;
    constexpr int kDefaultHeight = 120;
    const std::map<std::string, RmLandType> kLandTypes = {
        {"archipelago", RmLandType::Archipelago},
        {"continent", RmLandType::Continent},
        {"team-continent", RmLandType::TeamContinent},
        {"inland", RmLandType::Inland},
        {"mountainous", RmLandType::Mountainous}
    };

    struct MapSpec
    {
        uint32_t seed = 0;
        bool     seedSet = false;
        int      water = 50;
        int      cliffs = 100;
        int      width = kDefaultWidth;
        int      height = kDefaultHeight;
        int      connectivity = 100;
        std::string land = "inland";
        std::string theater = "temperate";
        int      roads = 0;
        int      highways = 0;
        int      veg = 50;
        int      ore = 50;
        int      slopes = 50;
        int      players = 2;
        int      startingArea = MapGenControls::DefaultStartingArea;
        bool     multiplayer = true;
        bool     tech = true;
        bool     stages = false;
        bool     saveMap = false;
        fs::path out;
        std::string label;
    };

    struct TheaterAssets
    {
        bool loaded = false;
        bool rampsLoaded = false;
        std::vector<std::vector<TileCellAttr>> tiles;
        std::vector<std::vector<TileCellAttr>> ramps;
    };

    std::string Narrow(const std::wstring& text)
    {
        if (text.empty())
            return {};
        const int size = ::WideCharToMultiByte(CP_UTF8, 0, text.c_str(),
                                               static_cast<int>(text.size()),
                                               nullptr, 0, nullptr, nullptr);
        std::string result(static_cast<size_t>(size), '\0');
        ::WideCharToMultiByte(CP_UTF8, 0, text.c_str(), static_cast<int>(text.size()),
                              result.data(), size, nullptr, nullptr);
        return result;
    }

    std::wstring Wide(const std::string& text)
    {
        if (text.empty())
            return {};
        const int size = ::MultiByteToWideChar(CP_UTF8, 0, text.c_str(),
                                               static_cast<int>(text.size()), nullptr, 0);
        std::wstring result(static_cast<size_t>(size), L'\0');
        ::MultiByteToWideChar(CP_UTF8, 0, text.c_str(), static_cast<int>(text.size()),
                              result.data(), size);
        return result;
    }

    std::string JsonEscape(const std::string& text)
    {
        std::string out;
        out.reserve(text.size() + 8);
        for (char c : text)
        {
            switch (c)
            {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20)
                    out += ' ';
                else
                    out += c;
            }
        }
        return out;
    }

    void Print(const std::string& text)
    {
        std::fwrite(text.data(), 1, text.size(), stdout);
        std::fputc('\n', stdout);
        std::fflush(stdout);
    }

    fs::path ExeDirectory()
    {
        wchar_t path[MAX_PATH] = {};
        ::GetModuleFileNameW(nullptr, path, MAX_PATH);
        return fs::path(path).parent_path();
    }

    // Walk upwards looking for the repository layout. Also honours
    // PREVIEW_REPO_ROOT so the driver can be moved.
    fs::path FindRepoRoot()
    {
        if (const wchar_t* env = _wgetenv(L"PREVIEW_REPO_ROOT"))
        {
            fs::path candidate(env);
            if (fs::exists(candidate / L"MapGenerator" / L"\u76f8\u5173INI" / L"temperatmd.ini"))
                return fs::weakly_canonical(candidate);
        }
        std::vector<fs::path> starts{ExeDirectory()};
        std::error_code ec;
        starts.push_back(fs::current_path(ec));
        for (fs::path start : starts)
        {
            for (int depth = 0; depth < 8 && !start.empty(); ++depth)
            {
                if (fs::exists(start / L"MapGenerator" / L"\u76f8\u5173INI" / L"temperatmd.ini")
                    && fs::exists(start / L"Release" / L"Resources" / L"HighPriority"))
                    return fs::weakly_canonical(start);
                if (start == start.root_path())
                    break;
                start = start.parent_path();
            }
        }
        return fs::weakly_canonical(ExeDirectory());
    }

    struct Paths
    {
        fs::path repo;
        fs::path iniDir;
        fs::path rampDir;
        fs::path tileRoot;
        fs::path defaultOut;
    };

    Paths ResolvePaths()
    {
        Paths paths;
        paths.repo = FindRepoRoot();
        paths.iniDir = paths.repo / L"MapGenerator" / L"\u76f8\u5173INI";
        paths.rampDir = paths.repo / L"Release" / L"Resources" / L"HighPriority";
        paths.tileRoot = paths.repo / L"Release" / L"MapGenerator-master" / L"Tile\u8d44\u6e90";
        paths.defaultOut = paths.repo / L"MapGenerator" / L"Release" / L"PreviewHarness" / L"out";
        return paths;
    }

    int ClampInt(long long value, int lo, int hi)
    {
        if (value < lo) return lo;
        if (value > hi) return hi;
        return static_cast<int>(value);
    }

    bool ParseUInt32(const std::wstring& text, uint32_t& out)
    {
        if (text.empty())
            return false;
        wchar_t* end = nullptr;
        errno = 0;
        const unsigned long long value = std::wcstoull(text.c_str(), &end, 0);
        if (end == text.c_str() || *end || errno == ERANGE || value > 0xFFFFFFFFull)
            return false;
        out = static_cast<uint32_t>(value);
        return true;
    }

    bool ParseInt(const std::wstring& text, int& out)
    {
        if (text.empty())
            return false;
        wchar_t* end = nullptr;
        const long value = std::wcstol(text.c_str(), &end, 0);
        if (end == text.c_str() || *end)
            return false;
        out = static_cast<int>(value);
        return true;
    }

    std::string MakeLabel(const MapSpec& spec)
    {
        std::ostringstream o;
        o << "s" << spec.seed << "-w" << spec.water;
        return o.str();
    }

    // Parse one argument vector. `requireSeed` is false only while parsing the
    // global defaults (a batch may supply every seed itself).
    bool ParseCase(const std::vector<std::wstring>& args, size_t begin, MapSpec& spec,
                   std::wstring& error)
    {
        for (size_t i = begin; i < args.size(); ++i)
        {
            std::wstring key = args[i];
            auto value = [&](std::wstring& out) -> bool {
                if (i + 1 >= args.size()) return false;
                out = args[++i];
                return true;
            };
            std::wstring text;
            int number = 0;
            if (key == L"--seed")
            {
                if (!value(text) || !ParseUInt32(text, spec.seed))
                { error = L"--seed needs a 32-bit unsigned value"; return false; }
                spec.seedSet = true;
            }
            else if (key == L"--water")
            {
                if (!value(text) || !ParseInt(text, number))
                { error = L"--water needs an integer"; return false; }
                spec.water = ClampInt(number, 0, 100);
            }
            else if (key == L"--cliffs")
            {
                if (!value(text) || !ParseInt(text, number))
                { error = L"--cliffs needs an integer"; return false; }
                spec.cliffs = ClampInt(number, 0, 100);
            }
            else if (key == L"--width")
            {
                if (!value(text) || !ParseInt(text, number) || number < 8 || number > 512)
                { error = L"--width needs 8..512"; return false; }
                spec.width = number;
            }
            else if (key == L"--height")
            {
                if (!value(text) || !ParseInt(text, number) || number < 8 || number > 512)
                { error = L"--height needs 8..512"; return false; }
                spec.height = number;
            }
            else if (key == L"--connectivity")
            {
                if (!value(text) || !ParseInt(text, number))
                { error = L"--connectivity needs an integer"; return false; }
                spec.connectivity = ClampInt(number, 0, 100);
            }
            else if (key == L"--land")
            {
                if (!value(text)) { error = L"--land needs a value"; return false; }
                const std::string land = Narrow(text);
                if (!kLandTypes.count(land))
                { error = L"--land must be archipelago, continent, team-continent, inland, or mountainous"; return false; }
                spec.land = land;
            }
            else if (key == L"--theater")
            {
                if (!value(text)) { error = L"--theater needs a value"; return false; }
                const std::string theater = Narrow(text);
                if (theater != "temperate" && theater != "snow")
                { error = L"--theater must be temperate or snow"; return false; }
                spec.theater = theater;
            }
            else if (key == L"--roads")
            {
                if (!value(text) || !ParseInt(text, number))
                { error = L"--roads needs an integer"; return false; }
                spec.roads = ClampInt(number, 0, 100);
            }
            else if (key == L"--players")
            {
                if (!value(text) || !ParseInt(text, number) || number < 0 || number > MapGenControls::MaximumPlayers)
                { error = L"--players must be from 0 to 8"; return false; }
                spec.players = number;
            }
            else if (key == L"--start-area")
            {
                if (!value(text) || !ParseInt(text, number) || number < MapGenControls::MinimumStartingArea)
                { error = L"--start-area needs an integer of at least 36"; return false; }
                spec.startingArea = number;
            }
            else if (key == L"--multiplayer")
            {
                if (!value(text) || !ParseInt(text, number) || (number != 0 && number != 1))
                { error = L"--multiplayer must be 0 or 1"; return false; }
                spec.multiplayer = number != 0;
            }
            else if (key == L"--highways")
            {
                if (!value(text) || !ParseInt(text, number))
                { error = L"--highways needs an integer"; return false; }
                spec.highways = ClampInt(number, 0, 100);
            }
            else if (key == L"--veg")
            {
                if (!value(text) || !ParseInt(text, number))
                { error = L"--veg needs an integer"; return false; }
                spec.veg = ClampInt(number, 0, 100);
            }
            else if (key == L"--ore")
            {
                if (!value(text) || !ParseInt(text, number))
                { error = L"--ore needs an integer"; return false; }
                spec.ore = ClampInt(number, 0, 100);
            }
            else if (key == L"--slopes")
            {
                if (!value(text) || !ParseInt(text, number))
                { error = L"--slopes needs an integer"; return false; }
                spec.slopes = ClampInt(number, 0, 100);
            }
            else if (key == L"--tech")
            {
                if (!value(text) || !ParseInt(text, number))
                { error = L"--tech needs 0 or 1"; return false; }
                spec.tech = number != 0;
            }
            else if (key == L"--out")
            {
                if (!value(text)) { error = L"--out needs a directory"; return false; }
                spec.out = fs::path(text);
            }
            else if (key == L"--label")
            {
                if (!value(text)) { error = L"--label needs a name"; return false; }
                spec.label = Narrow(text);
            }
            else if (key == L"--stages")
            {
                spec.stages = true;
            }
            else if (key == L"--save-map")
            {
                spec.saveMap = true;
            }
            else
            {
                error = L"unknown argument: " + key;
                return false;
            }
        }
        return true;
    }

    std::vector<std::wstring> SplitCommandLine(const std::wstring& line)
    {
        std::vector<std::wstring> out;
        std::wstring current;
        bool quoted = false;
        for (wchar_t c : line)
        {
            if (c == L'"')
            {
                quoted = !quoted;
            }
            else if (!quoted && (c == L' ' || c == L'\t'))
            {
                if (!current.empty()) { out.push_back(current); current.clear(); }
            }
            else
            {
                current.push_back(c);
            }
        }
        if (!current.empty())
            out.push_back(current);
        return out;
    }

    bool ReadBatch(const fs::path& file, const MapSpec& defaults, std::vector<MapSpec>& cases,
                   std::wstring& error)
    {
        std::ifstream in(file);
        if (!in)
        {
            error = L"cannot open batch file";
            return false;
        }
        std::string line;
        int lineNumber = 0;
        while (std::getline(in, line))
        {
            ++lineNumber;
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            size_t first = line.find_first_not_of(" \t");
            if (first == std::string::npos || line[first] == '#')
                continue;
            MapSpec spec = defaults;
            std::wstring parseError;
            const auto args = SplitCommandLine(Wide(line));
            if (!ParseCase(args, 0, spec, parseError))
            {
                std::wostringstream o;
                o << L"batch line " << lineNumber << L": " << parseError;
                error = o.str();
                return false;
            }
            if (spec.label.empty())
                spec.label = MakeLabel(spec);
            cases.push_back(spec);
        }
        return true;
    }

    fs::path BuildTheaterTileDir(const Paths& paths, const std::string& theater)
    {
        return paths.tileRoot / (theater == "snow" ? L"\u96ea\u5730" : L"\u6e29\u548c");
    }

    // Same load order as TerrainTests::LoadTheaterFixture: walk TileSet0000..,
    // resolve FileName, parse file%02d.tem for every TilesInSet entry.
    bool LoadTheaterAssets(const Paths& paths, const std::string& theater,
                           TheaterAssets& assets, std::wstring& error)
    {
        const bool snow = theater == "snow";
        const fs::path ini = paths.iniDir / (snow ? L"snowmd.ini" : L"temperatmd.ini");
        const fs::path root = BuildTheaterTileDir(paths, theater);
        if (!fs::exists(ini)) { error = L"missing theater INI: " + ini.wstring(); return false; }
        if (!fs::exists(root)) { error = L"missing theater TMP folder: " + root.wstring(); return false; }

        int running = 0;
        int loaded = 0;
        for (int set = 0; set < 1000; ++set)
        {
            wchar_t section[32] = {};
            swprintf_s(section, L"TileSet%04d", set);
            const int count = ::GetPrivateProfileIntW(section, L"TilesInSet", 0, ini.c_str());
            if (count <= 0)
                continue;
            wchar_t base[128] = {};
            ::GetPrivateProfileStringW(section, L"FileName", L"", base, 128, ini.c_str());
            assets.tiles.resize(static_cast<size_t>(running + count));
            for (int k = 0; k < count; ++k)
            {
                wchar_t name[160] = {};
                swprintf_s(name, L"%s%02d.%s", base, k + 1, snow ? L"sno" : L"tem");
                const fs::path file = root / name;
                std::ifstream input(file, std::ios::binary);
                std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(input)),
                                                 std::istreambuf_iterator<char>());
                if (bytes.empty())
                    continue;
                RandomMapGenerator::ParseTmpBuffer(assets.tiles[running + k],
                                                   bytes.data(), static_cast<int>(bytes.size()));
                ++loaded;
            }
            running += count;
        }
        std::ostringstream log;
        log << "theater=" << theater << " tiles_loaded=" << loaded << " tile_slots=" << running;
        Print(log.str());
        if (loaded < 250)
        {
            error = L"theater TMP fixture too small (need >= 250 real TMPs)";
            return false;
        }
        assets.loaded = true;
        return true;
    }

    // ramp01..10.tem from Release/Resources/HighPriority.
    bool LoadRampAssets(const Paths& paths, TheaterAssets& assets, std::wstring& error)
    {
        assets.ramps.assign(10, {});
        for (int i = 0; i < 10; ++i)
        {
            wchar_t name[32] = {};
            swprintf_s(name, L"ramp%02d.tem", i + 1);
            std::ifstream file(paths.rampDir / name, std::ios::binary);
            std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)),
                                             std::istreambuf_iterator<char>());
            if (bytes.empty())
            {
                error = std::wstring(L"missing ramp TMP: ") + name;
                return false;
            }
            RandomMapGenerator::ParseTmpBuffer(assets.ramps[i], bytes.data(),
                                               static_cast<int>(bytes.size()));
        }
        assets.rampsLoaded = true;
        return true;
    }

    struct MapStats
    {
        int waterCells = 0;
        int waterComponents = 0;
        int rivers = 0;
        int lakes = 0;
        int waterfallCells = 0;
        int waterfallComponents = 0;
        int shoreCells = 0;
        int cliffCells = 0;
        int waterCliffCells = 0;
        int rampCells = 0;
        int slopeCells = 0;
        int levelMin = 0;
        int levelMax = 0;
        int plateauBlocks = 0;
        int cliffAdjWater = 0;
        int structuralOverlaps = 0;
        int fillerOnlyLoops = 0;
        int hardErrors = 0;
    };

    struct FamilyRange
    {
        const char* name;
        const char* category;
        int base;
        int count;
    };

    std::vector<FamilyRange> FamilyRanges(const RandomMapGenerator& map)
    {
        std::vector<FamilyRange> ranges;
        auto add = [&](const char* name, const char* category, int base, int count) {
            FamilyRange r{name, category, base, count};
            ranges.push_back(r);
        };
        add("cliff", "cliff", TerrainConnectionTool::CliffBase(map), 40);
        add("water_cliff", "water_cliff", TerrainConnectionTool::WaterCliffsBase(map), 28);
        add("shore", "shore", TerrainConnectionTool::ShorePieces(map), 42);
        add("ramp", "ramp", TerrainConnectionTool::CliffRampsBase(map), 20);
        add("slope_pieces", "ramp", TerrainConnectionTool::SlopeSetPiecesBase(map), 10);
        add("ramp_base", "slope", TerrainConnectionTool::RampBase(map), 20);
        add("slope_pieces2", "ramp", TerrainConnectionTool::SlopeSetPieces2(map), 20);
        for (int family = 0; family < 4; ++family)
        {
            static const char* names[4] = {"waterfall_east", "waterfall_west",
                                           "waterfall_south", "waterfall_north"};
            add(names[family], "waterfall", TerrainConnectionTool::WaterfallBase(map, family), 4);
        }
        add("water", "water", TerrainConnectionTool::WaterTileIndex(map), 14);
        add("clear_to_green_lat", "lat", TerrainConnectionTool::ClearToGreenLat(map), 16);
        add("clear_to_rough_lat", "lat", TerrainConnectionTool::ClearToRoughLat(map), 16);
        add("clear_to_sand_lat", "lat", TerrainConnectionTool::ClearToSandLat(map), 16);
        add("clear_to_pave_lat", "lat", TerrainConnectionTool::ClearToPaveLat(map), 16);
        add("bridge", "bridge", TerrainConnectionTool::BridgeSet(map), 16);
        add("wood_bridge", "bridge", TerrainConnectionTool::WoodBridgeSet(map), 16);
        add("water_caves", "water_caves", TerrainConnectionTool::WaterCaves(map), 4);
        add("destroyable_cliffs", "cliff", TerrainConnectionTool::DestroyableCliffs(map), 2);
        add("height_base", "ground", TerrainConnectionTool::HeightBase(map), 30);
        add("green_ground", "ground", TerrainConnectionTool::GreenTile(map), 1);
        add("clear", "ground", TerrainConnectionTool::ClearTile(map), 1);
        add("rough", "ground", TerrainConnectionTool::RoughTile(map), 1);
        add("sand", "ground", TerrainConnectionTool::SandTile(map), 1);
        return ranges;
    }

    bool InRange(int tile, int base, int count)
    {
        return base >= 0 && count > 0 && tile >= base && tile < base + count;
    }

    int CountComponents(const MapGenConnections::Snapshot& scene,
                        const std::function<bool(int, int)>& isMember)
    {
        std::set<MapGenConnections::XY> remaining;
        for (const auto& entry : scene.cells)
            if (isMember(entry.first.first, entry.first.second))
                remaining.insert(entry.first);
        int components = 0;
        constexpr int ox[4] = {0, 1, 0, -1};
        constexpr int oy[4] = {-1, 0, 1, 0};
        while (!remaining.empty())
        {
            ++components;
            std::vector<MapGenConnections::XY> stack{*remaining.begin()};
            remaining.erase(remaining.begin());
            while (!stack.empty())
            {
                const auto at = stack.back();
                stack.pop_back();
                for (int d = 0; d < 4; ++d)
                {
                    const MapGenConnections::XY next{at.first + ox[d], at.second + oy[d]};
                    if (remaining.erase(next))
                        stack.push_back(next);
                }
            }
        }
        return components;
    }

    MapStats CollectStats(RandomMapGenerator& map)
    {
        using namespace MapGenConnections;
        const Snapshot scene = map.CaptureTerrainConnections();
        MapStats stats;
        const auto& auditStats = map.GetTerrainAuditStats();
        stats.plateauBlocks = auditStats.plateauBlocks;
        stats.cliffAdjWater = auditStats.cliffAdjWater;
        stats.structuralOverlaps = auditStats.structuralOverlaps;
        stats.fillerOnlyLoops = auditStats.fillerOnlyLoops;

        const int water = TerrainConnectionTool::WaterTileIndex(map);
        const int shore = TerrainConnectionTool::ShorePieces(map);
        const int cliff = TerrainConnectionTool::CliffBase(map);
        const int waterCliff = TerrainConnectionTool::WaterCliffsBase(map);
        const int ramps = TerrainConnectionTool::CliffRampsBase(map);
        const int slopePieces = TerrainConnectionTool::SlopeSetPiecesBase(map);
        const int rampBase = TerrainConnectionTool::RampBase(map);
        const int slopePieces2 = TerrainConnectionTool::SlopeSetPieces2(map);
        int waterfall[4];
        for (int i = 0; i < 4; ++i)
            waterfall[i] = TerrainConnectionTool::WaterfallBase(map, i);

        bool first = true;
        for (const auto& entry : scene.cells)
        {
            const auto& c = entry.second;
            if (InRange(c.tile, water, 14)) ++stats.waterCells;
            if (InRange(c.tile, shore, 42)) ++stats.shoreCells;
            if (InRange(c.tile, cliff, 40)) ++stats.cliffCells;
            if (InRange(c.tile, waterCliff, 28)) ++stats.waterCliffCells;
            if (InRange(c.tile, ramps, 20) || InRange(c.tile, slopePieces, 10)
                || InRange(c.tile, slopePieces2, 20))
                ++stats.rampCells;
            if (InRange(c.tile, rampBase, 20)) ++stats.slopeCells;
            bool isFall = false;
            for (int i = 0; i < 4; ++i)
                isFall = isFall || InRange(c.tile, waterfall[i], 4);
            if (isFall) ++stats.waterfallCells;
            if (first) { stats.levelMin = stats.levelMax = c.level; first = false; }
            stats.levelMin = (std::min)(stats.levelMin, c.level);
            stats.levelMax = (std::max)(stats.levelMax, c.level);
        }
        stats.waterComponents = CountComponents(scene, [&](int x, int y) {
            const auto found = scene.cells.find({x, y});
            return found != scene.cells.end() && InRange(found->second.tile, water, 14);
        });
        stats.waterfallComponents = CountComponents(scene, [&](int x, int y) {
            const auto found = scene.cells.find({x, y});
            if (found == scene.cells.end()) return false;
            for (int i = 0; i < 4; ++i)
                if (InRange(found->second.tile, waterfall[i], 4)) return true;
            return false;
        });
        stats.rivers = TerrainConnectionTool::PlannedRiverPaths(map);
        stats.lakes = TerrainConnectionTool::PlannedLakes(map);
        return stats;
    }

    void WriteJson(const fs::path& file, const MapSpec& spec, RandomMapGenerator& map,
                   const MapStats& stats, const MapGenConnections::Audit& audit,
                   const std::vector<FamilyRange>& families,
                   uint32_t globalSeed, uint32_t mapSeed, int terrainAttempt,
                   uint64_t loadMs, uint64_t generateMs, uint64_t totalMs)
    {
        using namespace MapGenConnections;
        std::ofstream out(file);
        out << "{\n";
        out << "  \"schema\": 1,\n";
        out << "  \"label\": \"" << JsonEscape(spec.label) << "\",\n";
        out << "  \"seed_user\": " << spec.seed << ",\n";
        out << "  \"global_seed\": " << globalSeed << ",\n";
        out << "  \"map_seed\": " << mapSeed << ",\n";
        out << "  \"terrain_attempt\": " << terrainAttempt << ",\n";
        out << "  \"params\": {\"water\": " << spec.water << ", \"cliffs\": " << spec.cliffs
            << ", \"width\": " << spec.width << ", \"height\": " << spec.height
            << ", \"connectivity\": " << spec.connectivity
            << ", \"land\": \"" << JsonEscape(spec.land) << "\""
            << ", \"theater\": \"" << JsonEscape(spec.theater) << "\""
            << ", \"highways\": " << spec.highways
            << ", \"roads\": " << spec.roads << ", \"vegetation\": " << spec.veg
            << ", \"ore\": " << spec.ore << ", \"slope_density\": " << spec.slopes
            << ", \"players\": " << spec.players << ", \"start_area\": " << spec.startingArea
            << ", \"multiplayer\": " << (spec.multiplayer ? "true" : "false")
            << ", \"tech\": " << (spec.tech ? "true" : "false") << "},\n";
        out << "  \"starting_areas\": [";
        const auto& start = map.GetStartingPoints();
        const auto& areas = map.GetStartingAreas();
        const auto& teams = map.GetStartingTeams();
        const auto budgets = map.MeasureResourceBudgets();
        const auto settings = map.GetSettings();
        for (size_t i = 0; i < areas.size(); ++i) {
            if (i) out << ',';
            const auto& budget = budgets[i][0];
            const auto& wild = budgets[i][1];
            const auto value = [&](const auto& minerals) {
                return minerals[1]*settings.OreValuePerUnit+minerals[3]*settings.GemValuePerUnit;
            };
            out << "\n    {\"x\": " << start[i].coords.X << ", \"y\": " << start[i].coords.Y
                << ", \"team\": " << (teams.empty() ? 0 : teams[i])
                << ", \"base_value\": " << value(budget) << ", \"outside_value\": " << value(wild)
                << ", \"ore\": " << budget[1] << ", \"gems\": " << budget[3]
                << ", \"pillars\": " << budget[4] << ", \"wild_ore\": " << wild[1]
                << ", \"wild_gems\": " << wild[3] << ", \"wild_pillars\": " << wild[4] << ", \"cells\": [";
            bool first = true;
            for (const auto at : areas[i]) {
                if (!first) out << ',';
                first = false;
                out << '[' << at.first << ',' << at.second << ']';
            }
            out << "]}";
        }
        out << "],\n";
        out << "  \"shared_resources\": [";
        bool shared = false;
        for (const auto& plot : map.GetResourceApproaches()) {
            const unsigned owners = plot.second;
            if (!(owners & (owners-1))) continue;
            if (shared) out << ',';
            shared = true;
            out << "\n    {\"x\": " << plot.first.first << ", \"y\": " << plot.first.second
                << ", \"owners\": " << owners << '}';
        }
        out << "],\n";
        out << "  \"map\": {\"map_width\": " << TerrainConnectionTool::MapWidth(map)
            << ", \"map_height\": " << TerrainConnectionTool::MapHeight(map)
            << ", \"visible_width\": " << TerrainConnectionTool::VisibleWidth(map)
            << ", \"visible_height\": " << TerrainConnectionTool::VisibleHeight(map)
            << ", \"cell_count\": " << TerrainConnectionTool::CellCount(map)
            << ", \"base_level\": " << TerrainConnectionTool::BaseLevel(map) << "},\n";
        out << "  \"timing_ms\": {\"asset_load\": " << loadMs
            << ", \"generate\": " << generateMs << ", \"total\": " << totalMs << "},\n";
        out << "  \"stats\": {\n";
        out << "    \"water_cells\": " << stats.waterCells << ",\n";
        out << "    \"water_components\": " << stats.waterComponents << ",\n";
        out << "    \"rivers\": " << stats.rivers << ",\n";
        out << "    \"lakes\": " << stats.lakes << ",\n";
        out << "    \"waterfall_cells\": " << stats.waterfallCells << ",\n";
        out << "    \"waterfall_components\": " << stats.waterfallComponents << ",\n";
        out << "    \"shore_cells\": " << stats.shoreCells << ",\n";
        out << "    \"cliff_cells\": " << stats.cliffCells << ",\n";
        out << "    \"water_cliff_cells\": " << stats.waterCliffCells << ",\n";
        out << "    \"ramp_cells\": " << stats.rampCells << ",\n";
        out << "    \"slope_cells\": " << stats.slopeCells << ",\n";
        out << "    \"plateau_blocks\": " << stats.plateauBlocks << ",\n";
        out << "    \"cliff_adjacent_water\": " << stats.cliffAdjWater << ",\n";
        out << "    \"structural_overlaps\": " << stats.structuralOverlaps << ",\n";
        out << "    \"filler_only_loops\": " << stats.fillerOnlyLoops << ",\n";
        out << "    \"level_min\": " << stats.levelMin << ",\n";
        out << "    \"level_max\": " << stats.levelMax << ",\n";
        out << "    \"hard_errors\": " << stats.hardErrors << "\n";
        out << "  },\n";
        out << "  \"families\": [";
        bool firstFamily = true;
        for (const auto& family : families)
        {
            if (!firstFamily) out << ",";
            firstFamily = false;
            out << "\n    {\"name\": \"" << family.name << "\", \"category\": \""
                << family.category << "\", \"base\": " << family.base
                << ", \"count\": " << family.count << "}";
        }
        out << "\n  ],\n";
        out << "  \"audit\": " << audit.Json();
        out << "}\n";
        if (!out)
            Print("WARN could not write json: " + Narrow(file.wstring()));
        else
            Print("  json  " + Narrow(file.filename().wstring()));
    }

    struct GenerationResult
    {
        uint64_t generateMs = 0;
        uint64_t totalMs = 0;
        uint64_t loadMs = 0;
        uint32_t globalSeed = 0;
        uint32_t mapSeed = 0;
        MapStats stats;
    };

    bool PrepareMap(RandomMapGenerator& map, const MapSpec& spec, const Paths& paths,
                    TheaterAssets& assets, uint64_t& loadMs, uint32_t& globalSeed,
                    uint32_t& mapSeed, MapGenConfig& cfg, std::wstring& error)
    {
        RandomMapGenerator::s_gameIniDir = paths.iniDir.wstring() + L"/";
        RandomMapGenerator::s_bUseHostData = true;

        const uint64_t setupStarted = GetTickCount64();
        if (!assets.loaded && !LoadTheaterAssets(paths, spec.theater, assets, error))
            return false;
        if (!assets.rampsLoaded && !LoadRampAssets(paths, assets, error))
            return false;
        loadMs = GetTickCount64() - setupStarted;

        map.SetTileCellAttrs(assets.tiles);

        // ---- host bridge settings (CMapGenBridge.cpp:175-181) --------------
        const int orePercent = std::clamp(spec.ore, 0, 100);
        RMGSettings settings = map.GetSettings();
        settings.MinTiberium = orePercent * 55 / 2;
        settings.MaxTiberium = orePercent * 55 / 2;
        settings.VegetationMinimums.assign(5, std::clamp(spec.veg, 0, 100));
        settings.VegetationMaximums.assign(5, std::clamp(spec.veg, 0, 100));
        map.SetSettings(settings);   // must precede RollGlobalOptions()

        // ---- seeds: one user seed -> the host's derived pair --------------
        const auto mix = [](uint32_t value) constexpr {
            value ^= value >> 16;
            value *= 0x85EBCA6Bu;
            value ^= value >> 13;
            value *= 0xC2B2AE35u;
            return value ^ (value >> 16);
        };
        const uint32_t derivedGlobalSeed = mix(spec.seed ^ 0x243F6A88u);
        const uint32_t derivedMapSeed = mix(spec.seed ^ 0xB7E15162u);
        globalSeed = derivedGlobalSeed;
        mapSeed = derivedMapSeed;

        cfg.landType = kLandTypes.at(spec.land);
        cfg.theater = spec.theater == "snow" ? 1 : 0;
        cfg.timeOfDay = 1;
        cfg.sizeSlider = 1;         // unused: overrideMapWidth/Height replace it
        cfg.playerCount = spec.players;
        cfg.startingArea = spec.startingArea;
        cfg.oreDensity = std::clamp(orePercent * 3 / 100, 0, 3);
        cfg.multiplayer = spec.multiplayer;
        cfg.overrideMapWidth = spec.width;
        cfg.overrideMapHeight = spec.height;

        cfg.global = map.RollGlobalOptions(derivedGlobalSeed);
        cfg.randomSeed = static_cast<uint32_t>(cfg.global.seed04C);
        cfg.mapRngSeed = derivedMapSeed;
        cfg.waterAmount = cfg.global.waterAmount;

        // ---- [Phase1] host slider overrides (bridge lines 206-217) --------
        cfg.global.cliffDensity = std::clamp(spec.cliffs, 0, 100);
        cfg.connectivity = std::clamp(spec.connectivity, 0, 100);
        cfg.SetEditorControls(spec.slopes, spec.veg, spec.tech, spec.roads);
        cfg.highwayDensity = spec.highways;
        cfg.waterAmount = std::clamp(spec.water, 0, 100);
        cfg.global.waterAmount = cfg.waterAmount;

        std::ostringstream log;
        log << "seeds user=" << spec.seed
            << " global=" << globalSeed << " map=" << mapSeed
            << " land=" << static_cast<int>(cfg.landType)
            << " water=" << cfg.waterAmount
            << " ext=" << spec.width << "x" << spec.height;
        Print(log.str());

        return true;
    }

    struct StageTrace
    {
        const MapSpec& spec;
        const fs::path& directory;
        uint64_t lastTick;
        uint64_t generateStarted = 0;
    };

    void ObserveStage(void* context, MapGenerationStage stage, const RandomMapGenerator& map)
    {
        auto& trace = *static_cast<StageTrace*>(context);
        if (trace.spec.stages)
        {
            const char* suffix = nullptr;
            switch (stage)
            {
            case MapGenerationStage::Initialize: suffix = "-stage0-pre-water.state"; break;
            case MapGenerationStage::Terrain: suffix = "-stage1-skeleton.state"; break;
            case MapGenerationStage::ShorePreparation: suffix = "-stage2-water.state"; break;
            case MapGenerationStage::Regions: suffix = "-stage3-regions.state"; break;
            case MapGenerationStage::Hills: suffix = "-stage4-hills.state"; break;
            default: break;
            }
            if (suffix && !TerrainConnectionTool::WriteConnectionState(
                    map, trace.directory / Wide(trace.spec.label + suffix)))
                Print(std::string("WARN could not write snapshot ") + suffix);
        }

        const uint64_t now = GetTickCount64();
        if (stage == MapGenerationStage::Initialize && trace.generateStarted == 0)
            trace.generateStarted = now;
        std::ostringstream line;
        line << "  stage " << MapGenerationStageName(stage) << " ms=" << (now - trace.lastTick);
        Print(line.str());
        trace.lastTick = now;
    }

    bool GenerateOne(const MapSpec& spec, const Paths& paths, const fs::path& outDir,
                     TheaterAssets& assets, GenerationResult& result, std::wstring& error)
    {
        const uint64_t totalStarted = GetTickCount64();
        auto map = std::make_unique<RandomMapGenerator>();
        std::error_code ec;
        fs::create_directories(outDir, ec);
        if (ec)
        {
            error = L"could not create the output directory";
            return false;
        }
        map->SetOutputDir(outDir.wstring());

        MapGenConfig cfg{};
        if (!PrepareMap(*map, spec, paths, assets, result.loadMs, result.globalSeed,
                        result.mapSeed, cfg, error))
            return false;

        StageTrace trace{spec, outDir, GetTickCount64()};
        const auto generation = map->GenerateMap(cfg, {&assets.ramps, ObserveStage, &trace});
        if (!generation.Succeeded())
        {
            error = Wide(std::string(MapGenerationStageName(generation.stage)) + ": " + generation.reason);
            if (generation.audit.HardErrors() > 0)
            {
                const auto rejected = spec.label + "-rejected";
                if (!TerrainConnectionTool::WriteConnectionState(*map, outDir / Wide(rejected + ".state")))
                    Print("WARN could not save the rejected state");
                std::ofstream report(outDir / Wide(rejected + ".audit.json"));
                report << generation.audit.Json();
                report.close();
                if (!report)
                    Print("WARN could not save the rejection report");
                if (spec.saveMap)
                {
                    const auto rejectedMap = outDir / Wide(rejected + ".yrm");
                    const auto stagedMap = outDir / Wide(rejected + ".yrm.tmp");
                    const bool saved = map->SaveMapFile(stagedMap.c_str());
                    if (saved)
                        fs::rename(stagedMap, rejectedMap, ec);
                    if (!saved || ec)
                    {
                        Print("WARN could not export the rejected editor map");
                        fs::remove(stagedMap, ec);
                    }
                    else
                        Print("  rejected map " + rejected + ".yrm");
                }
            }
            return false;
        }
        result.mapSeed = generation.mapSeed;
        if (generation.terrainAttempt)
            Print("  terrain recovery attempt=" + std::to_string(generation.terrainAttempt)
                + " map_seed=" + std::to_string(result.mapSeed));
        result.generateMs = GetTickCount64() - trace.generateStarted;

        // ---- final outputs -------------------------------------------------
        const uint64_t writeStarted = GetTickCount64();
        const fs::path stateFile = outDir / Wide(spec.label + ".state");
        if (!TerrainConnectionTool::WriteConnectionState(*map, stateFile))
        {
            error = L"could not write state file";
            return false;
        }
        Print("  state " + Narrow(stateFile.filename().wstring()));
        if (spec.saveMap)
        {
            const fs::path mapFile = outDir / Wide(spec.label + (spec.multiplayer ? ".yrm" : ".map"));
            if (!map->SaveMapFile(mapFile.c_str()))
            {
                error = L"could not export the editor map";
                return false;
            }
            Print("  map   " + Narrow(mapFile.filename().wstring()));
        }

        const uint64_t statsStarted = GetTickCount64();
        result.stats = CollectStats(*map);
        result.stats.hardErrors = generation.audit.HardErrors();
        result.totalMs = GetTickCount64() - totalStarted;
        WriteJson(outDir / Wide(spec.label + ".json"), spec, *map, result.stats, generation.audit,
                  FamilyRanges(*map), result.globalSeed, result.mapSeed, generation.terrainAttempt,
                  result.loadMs, result.generateMs, result.totalMs);
        {
            std::ostringstream o;
            o << "  post state_ms=" << (statsStarted - writeStarted)
              << " stats_ms=" << (GetTickCount64() - statsStarted);
            Print(o.str());
        }
        return true;
    }

    std::string Describe(const MapSpec& spec)
    {
        std::ostringstream o;
        o << "MAP label=" << spec.label << " seed=" << spec.seed
          << " water=" << spec.water << " cliffs=" << spec.cliffs
          << " connect=" << spec.connectivity
          << " size=" << spec.width << "x" << spec.height
          << " land=" << spec.land << " theater=" << spec.theater
          << " roads=" << spec.roads << " veg=" << spec.veg;
        return o.str();
    }
}

int wmain(int argc, wchar_t** argv)
{
    // Console output is ASCII; avoid CRLF translation surprises in captures.
    std::vector<std::wstring> args;
    args.reserve(static_cast<size_t>(argc));
    for (int i = 1; i < argc; ++i)
        args.emplace_back(argv[i]);

    const Paths paths = ResolvePaths();
    MapSpec defaults;
    defaults.out = paths.defaultOut;

    fs::path batchFile;
    std::vector<MapSpec> cases;
    std::wstring error;

    // First pass: batch + shared defaults (--out / --stages).
    for (size_t i = 0; i < args.size(); ++i)
    {
        if (args[i] == L"--batch")
        {
            if (i + 1 >= args.size())
            {
                Print("ERROR --batch needs a file");
                return 2;
            }
            batchFile = fs::path(args[++i]);
            continue;
        }
        if (args[i] == L"--out")
        {
            if (i + 1 >= args.size())
            {
                Print("ERROR --out needs a directory");
                return 2;
            }
            defaults.out = fs::path(args[++i]);
            continue;
        }
        if (args[i] == L"--stages")
            defaults.stages = true;
        if (args[i] == L"--save-map")
            defaults.saveMap = true;
    }

    if (!batchFile.empty())
    {
        if (!ReadBatch(batchFile, defaults, cases, error))
        {
            Print("ERROR " + Narrow(error));
            return 2;
        }
        if (cases.empty())
        {
            Print("ERROR batch file has no cases");
            return 2;
        }
    }
    else
    {
        MapSpec spec = defaults;
        if (!ParseCase(args, 0, spec, error))
        {
            Print("ERROR " + Narrow(error));
            return 2;
        }
        if (!spec.seedSet)
        {
            Print("ERROR --seed is required (or use --batch)");
            return 2;
        }
        cases.push_back(spec);
    }

    int failures = 0;
    uint64_t totalStarted = GetTickCount64();
    for (auto& spec : cases)
    {
        if (spec.out.empty())
            spec.out = paths.defaultOut;
        if (spec.label.empty())
            spec.label = MakeLabel(spec);
        Print("---- " + Describe(spec));
        TheaterAssets& assets = [&]() -> TheaterAssets& {
            static std::map<std::string, TheaterAssets> cache;
            return cache[spec.theater];
        }();
        GenerationResult result;
        std::wstring caseError;
        if (!GenerateOne(spec, paths, spec.out, assets, result, caseError))
        {
            ++failures;
            Print("FAIL " + spec.label + ": " + Narrow(caseError));
            continue;
        }
        std::ostringstream summary;
        summary << "DONE " << spec.label
                << " generate_ms=" << result.generateMs
                << " total_ms=" << result.totalMs
                << " load_ms=" << result.loadMs
                << " hard=" << result.stats.hardErrors
                << " water_cells=" << result.stats.waterCells
                << " water_components=" << result.stats.waterComponents
                << " rivers=" << result.stats.rivers
                << " lakes=" << result.stats.lakes
                << " waterfall_cells=" << result.stats.waterfallCells
                << " waterfall_components=" << result.stats.waterfallComponents
                << " cliffs=" << result.stats.cliffCells
                << " water_cliffs=" << result.stats.waterCliffCells
                << " ramps=" << result.stats.rampCells
                << " slopes=" << result.stats.slopeCells
                << " plateaus=" << result.stats.plateauBlocks;
        Print(summary.str());
    }

    const uint64_t elapsed = GetTickCount64() - totalStarted;
    std::ostringstream tail;
    tail << "SUMMARY maps=" << cases.size() << " failures=" << failures
         << " elapsed_ms=" << elapsed;
    Print(tail.str());
    return failures == 0 ? 0 : 1;
}
