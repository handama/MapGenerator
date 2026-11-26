// ============================================================================
// CliMain.cpp - the command-line build of the terrain generator.
//
// One process generates one map and writes one .yrm (or .map). Nothing else is
// produced: no rmg_diag.log, no .state frames, no radar file unless --radar is
// given, no profile output. The standard output is a line protocol so the GUI
// and any other caller can drive the tool without reimplementing a line of the
// generator.
//
// Protocol (one record per line, UTF-8, records start at column 0):
//
//   MAPGEN <version>                       always the first line
//   PARAM k=v [k=v ...]                    the parameters actually used
//   PROGRESS <percent>                     only with --progress
//   RADAR <path>                           only with --radar, after the frame
//   OUT <path>                             the map file that was written
//   STATS k=v [k=v ...]                    terrain counters and error totals
//   RESULT ok|failed k=v [k=v ...]         always the last line
//
// `reason=` in a failed RESULT takes the rest of the line, so it always comes
// last: message text may contain spaces. Values never contain a newline.
//
// Exit codes: 0 = map written, 1 = generation failed, 2 = bad arguments or I/O.
//
// Options (see also docs/CliProtocol.md):
//   --out <dir>          output directory (default: current directory)
//   --name/--label <file>  file name inside --out (default: rmg_<timestamp>.<ext>)
//   --type <single|multi>  single writes .map, multi writes .yrm (default multi)
//   --land <archipelago|continent|team-continent|inland|mountain>
//   --time <morning|afternoon|dusk|night>
//   --theater <temperate|snow>
//   --size <small|medium|large|huge>
//   --width / --height <n>  explicit generator extent (visible size + 4 / + 12)
//   --players <0..8>
//   --ore <low|medium|high|max | 0..100>
//   --water --cliffs --connectivity --veg --slopes --roads --highways <0..100>
//   --tech <0|1>
//   --start-area <cells>   minimum 36 unless --players is 0
//   --user-seed <n>        one editor-style seed -> global and map seeds
//   --seed <n>             global seed, 0 or missing = one per run
//   --map-seed <n>         terrain seed (0 = the retail constant)
//   --state <file>         also write the renderer's ".state" dump
//   --json <file>          also write the generation report (audit + stats)
//   --save-map             accepted for the harness/editor call shape (the map
//                          is always written)
//   --progress             emit PROGRESS records
//   --radar <png>          write the radar frame to <png>
//   --help, --version
// ============================================================================

#include "pch.h"

#include <windows.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwchar>
#include <fstream>
#include <string>
#include <vector>

#include "MapGen.h"
#include "MapGenControls.h"
#include "MapGenStateDump.h"

namespace
{
    const char* const kProtocolVersion = "1";

    // ---- output -----------------------------------------------------------
    // Everything goes through here so the encoding is decided once: the records
    // are UTF-8 and the console is switched to UTF-8 so a Chinese path stays
    // readable in both a terminal and a pipe.
    void Emit(const std::string& line)
    {
        std::fwrite(line.data(), 1, line.size(), stdout);
        std::fputc('\n', stdout);
        std::fflush(stdout);
    }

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

    std::string Narrow(const wchar_t* text)
    {
        return text ? Narrow(std::wstring(text)) : std::string();
    }

    // ---- options ----------------------------------------------------------
    enum class MapType { Single, Multi };

    struct Options
    {
        std::wstring out;          // empty = current directory
        std::wstring name;         // empty = timestamp
        MapType type = MapType::Multi;
        RmLandType land = RmLandType::Continent;
        int time = 1;              // afternoon
        int theater = 0;           // temperate
        int size = 1;              // medium
        int players = 2;
        int ore = 1;               // medium
        int startArea = MapGenControls::DefaultStartingArea;
        int highway = 50;

        // Editor sliders. -1 = leave whatever the seed rolled, which is the
        // behaviour of the tool when only --seed is given.
        int width = 0;             // 0 = derive from --size
        int height = 0;
        int water = -1;
        int cliffs = -1;
        int connectivity = -1;
        int vegetation = -1;
        int slopes = -1;
        int roads = -1;
        int highways = -1;
        int tech = -1;             // 0/1, -1 = leave
        int orePercent = -1;       // 0..100 when --ore was a number

        uint32_t seed = 0;         // 0 = one per run
        uint32_t mapSeed = 0;      // 0 = the retail constant
        uint32_t userSeed = 0;     // editor-style single seed
        bool userSeedSet = false;

        std::wstring statePath;    // empty = no .state dump
        std::wstring jsonPath;     // empty = no report
        std::wstring gameIni;      // empty = next to the executable
        std::wstring tileArt;      // empty = <exe>\..\..\tile art folder
        bool progress = false;
        std::wstring radar;        // empty = no picture
        bool help = false;
        bool version = false;
    };

    const wchar_t* const kUsage =
        L"MapGeneratorCli - generate one RMG map\n"
        L"\n"
        L"  --out <dir>            output directory (default: current directory)\n"
        L"  --name, --label <file> file name inside --out (default rmg_<timestamp>)\n"
        L"  --type <single|multi>  single = .map, multi = .yrm (default multi)\n"
        L"  --land <name>          archipelago | continent | team-continent | inland | mountain\n"
        L"  --time <name>          morning | afternoon | dusk | night\n"
        L"  --theater <name>       temperate | snow\n"
        L"  --size <name>          small | medium | large | huge\n"
        L"  --width <n> --height <n>  explicit extent (visible size + 4 / + 12)\n"
        L"  --players <0..8>\n"
        L"  --ore <name|0..100>    low | medium | high | max, or the slider's percent\n"
        L"  --water --cliffs --connectivity --veg --slopes --roads --highways <0..100>\n"
        L"  --tech <0|1>\n"
        L"  --start-area <cells>   minimum 36 unless --players is 0\n"
        L"  --user-seed <n>        one seed -> the global and map seeds (editor style)\n"
        L"  --seed <n>             global seed, 0 = one per run\n"
        L"  --map-seed <n>         terrain seed, 0 = the retail constant\n"
        L"  --state <file>         also write the renderer's .state dump\n"
        L"  --json <file>          also write the report (audit, stats)\n"
        L"  --game-ini <dir>       folder with rulesmd.ini / temperatmd.ini\n"
        L"  --tile-art <dir>       folder holding 温和\\ / 雪地\\ theater art\n"
        L"  --save-map             accepted for the editor call shape; always writes\n"
        L"  --progress             emit PROGRESS records for a caller with a bar\n"
        L"  --radar <png>          also write the radar frame\n"
        L"  --help, --version\n";

    bool ParseUInt32(const std::wstring& text, uint32_t& out)
    {
        if (text.empty())
            return false;
        wchar_t* end = nullptr;
        errno = 0;
        const unsigned long long value = std::wcstoull(text.c_str(), &end, 0);
        if (end == text.c_str() || *end != 0 || errno == ERANGE || value > 0xFFFFFFFFull)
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
        if (end == text.c_str() || *end != 0)
            return false;
        out = static_cast<int>(value);
        return true;
    }

    bool EqualsIgnoreCase(const std::wstring& text, const wchar_t* expected)
    {
        return _wcsicmp(text.c_str(), expected) == 0;
    }

    // Each table entry maps a command-line word to the value the editor's
    // dialog would have produced for the same row.
    bool ParseNamed(const std::wstring& text, const wchar_t* const* names, int count, int& out)
    {
        for (int i = 0; i < count; ++i)
        {
            if (EqualsIgnoreCase(text, names[i]))
            {
                out = i;
                return true;
            }
        }
        return false;
    }

    const wchar_t* const kLandNames[] =
        { L"archipelago", L"continent", L"team-continent", L"inland", L"mountain" };
    const wchar_t* const kTimeNames[] =
        { L"morning", L"afternoon", L"dusk", L"night" };
    const wchar_t* const kTheaterNames[] =
        { L"temperate", L"snow" };
    const wchar_t* const kSizeNames[] =
        { L"small", L"medium", L"large", L"huge" };
    const wchar_t* const kOreNames[] =
        { L"low", L"medium", L"high", L"max" };

    bool ParseOptions(int argc, wchar_t** argv, Options& options, std::wstring& error)
    {
        const auto value = [&](int& index, std::wstring& out) {
            if (index + 1 >= argc)
                return false;
            out = argv[++index];
            return true;
        };

        for (int i = 1; i < argc; ++i)
        {
            std::wstring arg = argv[i];
            std::wstring text;
            if (EqualsIgnoreCase(arg, L"--help") || EqualsIgnoreCase(arg, L"-h"))
            {
                options.help = true;
                continue;
            }
            if (EqualsIgnoreCase(arg, L"--version"))
            {
                options.version = true;
                continue;
            }
            if (EqualsIgnoreCase(arg, L"--progress"))
            {
                options.progress = true;
                continue;
            }
            if (EqualsIgnoreCase(arg, L"--out"))
            {
                if (!value(i, options.out))
                {
                    error = L"--out needs a directory";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--name") || EqualsIgnoreCase(arg, L"--label"))
            {
                if (!value(i, options.name))
                {
                    error = L"--name needs a file name";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--radar"))
            {
                if (!value(i, options.radar))
                {
                    error = L"--radar needs a PNG path";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--type"))
            {
                if (!value(i, text) || (!EqualsIgnoreCase(text, L"single") && !EqualsIgnoreCase(text, L"multi")))
                {
                    error = L"--type takes single or multi";
                    return false;
                }
                options.type = EqualsIgnoreCase(text, L"single") ? MapType::Single : MapType::Multi;
            }
            else if (EqualsIgnoreCase(arg, L"--land"))
            {
                int index = 0;
                if (!value(i, text) || (!ParseNamed(text, kLandNames, 5, index) &&
                                        !(EqualsIgnoreCase(text, L"mountainous") &&
                                          ParseNamed(L"mountain", kLandNames, 5, index))))
                {
                    error = L"--land takes archipelago, continent, team-continent, inland or mountain";
                    return false;
                }
                options.land = static_cast<RmLandType>(index);
            }
            else if (EqualsIgnoreCase(arg, L"--time"))
            {
                if (!value(i, text) || !ParseNamed(text, kTimeNames, 4, options.time))
                {
                    error = L"--time takes morning, afternoon, dusk or night";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--theater"))
            {
                if (!value(i, text) || !ParseNamed(text, kTheaterNames, 2, options.theater))
                {
                    error = L"--theater takes temperate or snow";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--size"))
            {
                if (!value(i, text) || !ParseNamed(text, kSizeNames, 4, options.size))
                {
                    error = L"--size takes small, medium, large or huge";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--ore"))
            {
                if (!value(i, text))
                {
                    error = L"--ore takes low, medium, high, max or a percent";
                    return false;
                }
                if (ParseNamed(text, kOreNames, 4, options.ore))
                {
                    options.orePercent = -1;
                }
                else if (!ParseInt(text, options.orePercent) || options.orePercent < 0
                         || options.orePercent > 100)
                {
                    error = L"--ore takes low, medium, high, max or 0 to 100";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--players"))
            {
                if (!value(i, text) || !ParseInt(text, options.players)
                    || options.players < 0 || options.players > MapGenControls::MaximumPlayers)
                {
                    error = L"--players takes 0 to 8";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--start-area"))
            {
                if (!value(i, text) || !ParseInt(text, options.startArea) || options.startArea <= 0)
                {
                    error = L"--start-area takes a positive cell count";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--highway"))
            {
                if (!value(i, text) || !ParseInt(text, options.highway)
                    || options.highway < 0 || options.highway > 100)
                {
                    error = L"--highway takes 0 to 100";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--seed"))
            {
                if (!value(i, text) || !ParseUInt32(text, options.seed))
                {
                    error = L"--seed takes a 32-bit unsigned number";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--map-seed"))
            {
                if (!value(i, text) || !ParseUInt32(text, options.mapSeed))
                {
                    error = L"--map-seed takes a 32-bit unsigned number";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--user-seed"))
            {
                if (!value(i, text) || !ParseUInt32(text, options.userSeed))
                {
                    error = L"--user-seed takes a 32-bit unsigned number";
                    return false;
                }
                options.userSeedSet = true;
            }
            else if (EqualsIgnoreCase(arg, L"--width") || EqualsIgnoreCase(arg, L"--height"))
            {
                int& target = EqualsIgnoreCase(arg, L"--width") ? options.width : options.height;
                if (!value(i, text) || !ParseInt(text, target) || target <= 0)
                {
                    error = arg + L" takes a positive extent";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--water") || EqualsIgnoreCase(arg, L"--cliffs")
                     || EqualsIgnoreCase(arg, L"--connectivity") || EqualsIgnoreCase(arg, L"--veg")
                     || EqualsIgnoreCase(arg, L"--vegetation") || EqualsIgnoreCase(arg, L"--slopes")
                     || EqualsIgnoreCase(arg, L"--roads") || EqualsIgnoreCase(arg, L"--highways"))
            {
                int* target = EqualsIgnoreCase(arg, L"--water") ? &options.water
                    : EqualsIgnoreCase(arg, L"--cliffs") ? &options.cliffs
                    : EqualsIgnoreCase(arg, L"--connectivity") ? &options.connectivity
                    : (EqualsIgnoreCase(arg, L"--veg") || EqualsIgnoreCase(arg, L"--vegetation"))
                        ? &options.vegetation
                    : EqualsIgnoreCase(arg, L"--slopes") ? &options.slopes
                    : EqualsIgnoreCase(arg, L"--roads") ? &options.roads
                    : &options.highways;
                if (!value(i, text) || !ParseInt(text, *target) || *target < 0 || *target > 100)
                {
                    error = arg + L" takes 0 to 100";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--tech"))
            {
                if (!value(i, text) || !ParseInt(text, options.tech)
                    || (options.tech != 0 && options.tech != 1))
                {
                    error = L"--tech takes 0 or 1";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--state"))
            {
                if (!value(i, options.statePath))
                {
                    error = L"--state needs a file path";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--game-ini"))
            {
                if (!value(i, options.gameIni))
                {
                    error = L"--game-ini needs a folder";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--tile-art"))
            {
                if (!value(i, options.tileArt))
                {
                    error = L"--tile-art needs a folder";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--json"))
            {
                if (!value(i, options.jsonPath))
                {
                    error = L"--json needs a file path";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--save-map"))
            {
                // The editor and the harness both pass it; the map is written
                // unconditionally, so this only has to be accepted.
            }
            else
            {
                error = L"unknown option " + arg;
                return false;
            }
        }

        if (options.players > 0 && options.startArea < MapGenControls::MinimumStartingArea)
            options.startArea = MapGenControls::MinimumStartingArea;
        return true;
    }

    // ---- output paths ------------------------------------------------------
    std::wstring CurrentDirectory()
    {
        wchar_t buffer[MAX_PATH] = {};
        const DWORD length = ::GetCurrentDirectoryW(MAX_PATH, buffer);
        return length ? std::wstring(buffer, length) : std::wstring();
    }

    std::wstring TimestampName(MapType type)
    {
        SYSTEMTIME now = {};
        ::GetLocalTime(&now);
        wchar_t name[64] = {};
        swprintf_s(name, ARRAYSIZE(name), L"rmg_%04d%02d%02d_%02d%02d%02d%s",
                   now.wYear, now.wMonth, now.wDay, now.wHour, now.wMinute, now.wSecond,
                   type == MapType::Multi ? L".yrm" : L".map");
        return name;
    }

    bool HasExtension(const std::wstring& name)
    {
        const size_t dot = name.find_last_of(L'.');
        const size_t slash = name.find_last_of(L"\\/");
        return dot != std::wstring::npos && (slash == std::wstring::npos || dot > slash);
    }

    bool MakeDirectory(const std::wstring& path)
    {
        const DWORD attributes = ::GetFileAttributesW(path.c_str());
        if (attributes != INVALID_FILE_ATTRIBUTES && (attributes & FILE_ATTRIBUTE_DIRECTORY))
            return true;
        if (::CreateDirectoryW(path.c_str(), nullptr) != 0)
            return true;
        if (::GetLastError() == ERROR_ALREADY_EXISTS)
            return true;

        // One level missing at a time: create the parents, then this one.
        const size_t slash = path.find_last_of(L"\\/");
        if (slash == std::wstring::npos || slash < 2)
            return false;
        const std::wstring parent = path.substr(0, slash);
        if (!MakeDirectory(parent))
            return false;
        return ::CreateDirectoryW(path.c_str(), nullptr) != 0
            || ::GetLastError() == ERROR_ALREADY_EXISTS;
    }

    std::wstring JoinPath(const std::wstring& directory, const std::wstring& name)
    {
        if (directory.empty())
            return name;
        const wchar_t last = directory.back();
        if (last == L'\\' || last == L'/')
            return directory + name;
        return directory + L"\\" + name;
    }

    // out/map.state -> out/map-rejected.state, out/map.json -> out/map-rejected.audit.json
    std::wstring RejectedPath(const std::wstring& path, const wchar_t* suffix)
    {
        const size_t dot = path.find_last_of(L'.');
        const size_t slash = path.find_last_of(L"\\/");
        if (dot == std::wstring::npos || (slash != std::wstring::npos && dot < slash))
            return path + suffix;
        return path.substr(0, dot) + suffix + path.substr(dot);
    }

    std::string JsonEscape(const std::string& text)
    {
        std::string out;
        out.reserve(text.size() + 2);
        for (const char c : text)
        {
            switch (c)
            {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default: out += c; break;
            }
        }
        return out;
    }

// The report the window reads for its "pending review" label, and the only machine
    // readable form of the audit. `audit` is the generator's own JSON.
    bool WriteReport(const std::wstring& path, const Options& options, const MapGenConfig& config,
                     const RandomMapGenerator& map, const MapGenerationResult& generation,
                     uint32_t userSeed, uint32_t globalSeed, uint32_t mapSeed)
    {
        std::ofstream out(path.c_str());
        if (!out)
            return false;

        const TerrainAuditStats& stats = map.GetTerrainAuditStats();
        out << "{\n";
        out << "  \"schema\": 1,\n";
        out << "  \"label\": \"" << JsonEscape(Narrow(options.name)) << "\",\n";
        out << "  \"seed_user\": " << userSeed << ",\n";
        out << "  \"global_seed\": " << globalSeed << ",\n";
        out << "  \"map_seed\": " << mapSeed << ",\n";
        out << "  \"terrain_attempt\": " << generation.terrainAttempt << ",\n";
        out << "  \"params\": {\"land\": \"" << Narrow(kLandNames[static_cast<int>(options.land)])
            << "\", \"theater\": \"" << Narrow(kTheaterNames[options.theater])
            << "\", \"players\": " << options.players
            << ", \"width\": " << options.width << ", \"height\": " << options.height
            << ", \"water\": " << config.waterAmount
            << ", \"cliffs\": " << config.global.cliffDensity
            << ", \"connectivity\": " << config.connectivity
            << ", \"vegetation\": " << options.vegetation
            << ", \"ore\": " << config.oreDensity
            << ", \"slope_density\": " << options.slopes
            << ", \"roads\": " << options.roads
            << ", \"highways\": " << config.highwayDensity
            << ", \"tech\": " << (options.tech == 0 ? "false" : "true")
            << ", \"start_area\": " << options.startArea
            << ", \"multiplayer\": " << (options.type == MapType::Multi ? "true" : "false")
            << "},\n";
        out << "  \"map\": {\"map_width\": " << TerrainConnectionTool::MapWidth(map)
            << ", \"map_height\": " << TerrainConnectionTool::MapHeight(map)
            << ", \"visible_width\": " << TerrainConnectionTool::VisibleWidth(map)
            << ", \"visible_height\": " << TerrainConnectionTool::VisibleHeight(map)
            << ", \"cell_count\": " << TerrainConnectionTool::CellCount(map)
            << ", \"base_level\": " << TerrainConnectionTool::BaseLevel(map) << "},\n";
        out << "  \"stats\": {\"cells\": " << stats.cells
            << ", \"water_cells\": " << stats.waterCells
            << ", \"shore_cells\": " << stats.shoreCells
            << ", \"cliff_cells\": " << stats.cliffCells
            << ", \"water_cliff_cells\": " << stats.waterCliffCells
            << ", \"ramp_cells\": " << stats.rampCells
            << ", \"bare_cells\": " << stats.bareCells
            << ", \"high_cells\": " << stats.highCells
            << ", \"fallback_pieces\": " << stats.fallbackPieces
            << ", \"seam_fixes\": " << stats.seamFixes
            << ", \"hard_errors\": " << generation.audit.HardErrors() << "},\n";
        out << "  \"audit\": " << generation.audit.Json();
        out << "}\n";
        return static_cast<bool>(out);
    }

    // ---- generation --------------------------------------------------------
    struct ProgressState
    {
        bool enabled = false;
    };

    void OnProgress(void* context, int percent)
    {
        const auto* state = static_cast<const ProgressState*>(context);
        if (state == nullptr || !state->enabled)
            return;
        Emit("PROGRESS " + std::to_string(percent));
    }

    const char* TerrainBranchName(MapTerrainBranch terrain)
    {
        switch (terrain)
        {
        case MapTerrainBranch::Dry:         return "dry";
        case MapTerrainBranch::InlandWater: return "inland-water";
        case MapTerrainBranch::Ocean:       return "ocean";
        }
        return "unknown";
    }

    // Quotes a free-form failure reason: the protocol reserves everything after
    // "reason=" to the end of the line, so no quoting is needed, only newlines.
    std::string OneLine(const std::string& text)
    {
        std::string out;
        out.reserve(text.size());
        for (char c : text)
            out.push_back(c == '\r' || c == '\n' ? ' ' : c);
        return out;
    }
}

int wmain(int argc, wchar_t** argv)
{
    ::SetConsoleOutputCP(CP_UTF8);

    Options options;
    std::wstring error;
    Emit(std::string("MAPGEN ") + kProtocolVersion);

    if (!ParseOptions(argc, argv, options, error))
    {
        Emit("ERROR " + Narrow(error));
        Emit(Narrow(kUsage));
        return 2;
    }
    if (options.help)
    {
        Emit(Narrow(kUsage));
        return 0;
    }
    if (options.version)
    {
        Emit(std::string("VERSION ") + kProtocolVersion);
        return 0;
    }

    // The standalone tool reads RMGMD.INI from its own folder, exactly like the
    // GUI build. The editor extension leaves the defaults alone instead.
    RandomMapGenerator::s_bLoadRmgmdIni = true;

    // A caller that ships the game data elsewhere (the window runs the tool from
    // the repository) points the generator at it instead of relying on the
    // module-relative search.
    const auto withSeparator = [](std::wstring path) {
        if (!path.empty() && path.back() != L'\\' && path.back() != L'/')
            path += L'\\';
        return path;
    };
    if (!options.gameIni.empty())
        RandomMapGenerator::s_gameIniDir = withSeparator(options.gameIni);
    if (!options.tileArt.empty())
        RandomMapGenerator::s_tileArtDir = withSeparator(options.tileArt);

    if (options.out.empty())
        options.out = CurrentDirectory();
    if (options.out.empty())
    {
        Emit("ERROR could not resolve the current directory");
        return 2;
    }
    if (!MakeDirectory(options.out))
    {
        Emit("ERROR cannot create the output directory " + Narrow(options.out));
        return 2;
    }

    if (options.name.empty())
        options.name = TimestampName(options.type);
    else if (!HasExtension(options.name))
        options.name += options.type == MapType::Multi ? L".yrm" : L".map";

    // Editor-style seeds: one number in, the same derived pair the bridge and
    // the preview harness use, so a seed from the editor dialog lands on the
    // same map here.
    if (options.userSeedSet)
    {
        const auto mix = [](uint32_t value) constexpr {
            value ^= value >> 16;
            value *= 0x85EBCA6Bu;
            value ^= value >> 13;
            value *= 0xC2B2AE35u;
            return value ^ (value >> 16);
        };
        options.seed = mix(options.userSeed ^ 0x243F6A88u);
        options.mapSeed = mix(options.userSeed ^ 0xB7E15162u);
    }
    const uint32_t seed = options.seed != 0 ? options.seed : static_cast<uint32_t>(::GetTickCount());
    const uint32_t userSeed = options.userSeedSet ? options.userSeed : seed;

    {
        const std::string land = Narrow(kLandNames[static_cast<int>(options.land)]);
        const std::string time = Narrow(kTimeNames[options.time]);
        const std::string theater = Narrow(kTheaterNames[options.theater]);
        const std::string size = Narrow(kSizeNames[options.size]);
        const std::string ore = options.orePercent >= 0 ? std::to_string(options.orePercent)
                                                        : Narrow(kOreNames[options.ore]);
        const std::string type = options.type == MapType::Multi ? "multi" : "single";
        Emit("PARAM land=" + land + " theater=" + theater + " time=" + time
             + " players=" + std::to_string(options.players) + " size=" + size
             + " ore=" + ore + " type=" + type
             + " start-area=" + std::to_string(options.startArea)
             + " highway=" + std::to_string(options.highways >= 0 ? options.highways : options.highway));
        char seeds[128] = {};
        std::snprintf(seeds, sizeof(seeds), "PARAM seed=%u map-seed=%u", seed, options.mapSeed);
        Emit(seeds);
    }

    RandomMapGenerator map;

    // A diagnostic build writes its rmg_diag.log here; a shipping build has no
    // writer to place. Set before the first call into the generator either way.
    map.SetOutputDir(options.out);

    // The editor fixes ore and vegetation before rolling, so a slider value has
    // to reach the settings as well as the config.
    if (options.orePercent >= 0 || options.vegetation >= 0)
    {
        RMGSettings settings = map.GetSettings();
        if (options.orePercent >= 0)
            settings.MinTiberium = settings.MaxTiberium = options.orePercent * 55 / 2;
        if (options.vegetation >= 0)
        {
            settings.VegetationMinimums.assign(5, options.vegetation);
            settings.VegetationMaximums.assign(5, options.vegetation);
        }
        map.SetSettings(settings);
    }

    MapGenConfig config = {};
    config.landType = options.land;
    config.theater = options.theater;
    config.timeOfDay = options.time;
    config.sizeSlider = options.size;
    config.startingArea = options.startArea;
    config.playerCount = options.players;
    config.oreDensity = options.ore;
    config.highwayDensity = options.highway;
    config.multiplayer = options.type == MapType::Multi;
    if (options.width > 0)
        config.overrideMapWidth = options.width;
    if (options.height > 0)
        config.overrideMapHeight = options.height;
    if (options.orePercent >= 0)
        config.oreDensity = std::clamp(options.orePercent * 3 / 100, 0, 3);

    // Same two-seed model as the GUI: the global seed rolls the world options,
    // the map seed sequences the terrain body itself (0 = retail constant).
    config.global = map.RollGlobalOptions(seed);
    config.randomSeed = static_cast<uint32_t>(config.global.seed04C);
    config.mapRngSeed = options.mapSeed;
    config.waterAmount = config.global.waterAmount;

    // The editor applies its sliders after the roll; so does this.
    if (options.cliffs >= 0)
        config.global.cliffDensity = std::clamp(options.cliffs, 0, 100);
    if (options.connectivity >= 0)
        config.connectivity = std::clamp(options.connectivity, 0, 100);
    if (options.slopes >= 0 || options.vegetation >= 0 || options.roads >= 0 || options.tech >= 0)
        config.SetEditorControls(options.slopes >= 0 ? options.slopes : 50,
                                 options.vegetation >= 0 ? options.vegetation : 50,
                                 options.tech != 0,
                                 options.roads >= 0 ? options.roads : -1);
    if (options.highways >= 0)
        config.highwayDensity = MapGenControls::Percent(options.highways);
    if (options.water >= 0)
    {
        config.waterAmount = MapGenControls::Percent(options.water);
        config.global.waterAmount = config.waterAmount;
    }

    ProgressState progress;
    progress.enabled = options.progress;
    map.SetProgressSink(OnProgress, &progress);

    const MapGenerationResult generation = map.GenerateMap(config);
    map.SetProgressSink(nullptr, nullptr);

    const std::wstring mapPath = JoinPath(options.out, options.name);

    if (!generation.Succeeded())
    {
        // Keep the rejected terrain for the renderer and for a bug report: the
        // caller asked for a state/report path, so it gets the broken map under
        // the "-rejected" name instead of nothing.
        if (!options.statePath.empty())
            TerrainConnectionTool::WriteConnectionState(map, RejectedPath(options.statePath, L"-rejected"));
        if (!options.jsonPath.empty())
            WriteReport(RejectedPath(options.jsonPath, L"-rejected.audit"), options, config, map,
                        generation, userSeed, seed, options.mapSeed);
        if (!options.statePath.empty() || !options.jsonPath.empty())
            map.SaveMapFile(RejectedPath(mapPath, L"-rejected").c_str());

        char line[64] = {};
        std::snprintf(line, sizeof(line), "RESULT failed stage=%s hard=%d reason=",
                      MapGenerationStageName(generation.stage),
                      generation.audit.HardErrors());
        Emit(line + OneLine(generation.reason));
        return 1;
    }

    if (!options.radar.empty())
    {
        map.ComputeRadarImage();
        if (map.SaveRadarPreview(options.radar.c_str()))
            Emit("RADAR " + Narrow(options.radar));
        else
            Emit("WARN could not write the radar frame");
    }

    if (!map.SaveMapFile(mapPath.c_str()))
    {
        char line[64] = {};
        std::snprintf(line, sizeof(line), "RESULT failed stage=save hard=0 reason=");
        Emit(line + OneLine("could not write " + Narrow(mapPath)));
        return 1;
    }

    Emit("OUT " + Narrow(mapPath));

    if (!options.statePath.empty())
    {
        if (TerrainConnectionTool::WriteConnectionState(map, options.statePath))
            Emit("STATE " + Narrow(options.statePath));
        else
            Emit("WARN could not write the state dump");
    }
    if (!options.jsonPath.empty())
    {
        if (WriteReport(options.jsonPath, options, config, map, generation, userSeed, seed, options.mapSeed))
            Emit("REPORT " + Narrow(options.jsonPath));
        else
            Emit("WARN could not write the report");
    }

    const TerrainAuditStats& stats = map.GetTerrainAuditStats();
    {
        char line[320] = {};
        std::snprintf(line, sizeof(line),
            "STATS cells=%d water=%d shore=%d cliff=%d ramp=%d watercliff=%d bare=%d high=%d"
            " hard=%d fallback=%d seam=%d cliff-partial=%d",
            stats.cells, stats.waterCells, stats.shoreCells, stats.cliffCells, stats.rampCells,
            stats.waterCliffCells, stats.bareCells, stats.highCells,
            generation.audit.HardErrors(), stats.fallbackPieces, stats.seamFixes, stats.cliffPartial);
        Emit(line);
    }
    {
        const MapSizeResult& mapSize = map.GetSize();
        char line[192] = {};
        std::snprintf(line, sizeof(line),
            "RESULT ok attempt=%d terrain=%s water=%d width=%d height=%d",
            generation.terrainAttempt, TerrainBranchName(generation.terrain),
            map.GetWaterAmount(), mapSize.mapWidth, mapSize.mapHeight);
        Emit(line);
    }
    return 0;
}
