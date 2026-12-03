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
//   FALLBACK mode=k stage=k hard=n reason=text  a fallback map has been saved
//   PROGRESS <percent>                     only with --progress
//   RADAR <path>                           only with --radar, after the frame
//   OUT <path>                             the map file that was written
//   PREVIEW <path>                         only with --render-preview, after
//                                          the picture of that map was written
//   STATS k=v [k=v ...]                    terrain counters and error totals
//   TIMING generation-ms=n                 terrain generation including retries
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
//   --width / --height <n>  full map dimensions, each >= 12 and sum < 512
//   --random-size          size for player starts or roll each dimension from 60 to 200 with zero players
//   --players <0..8>
//   --ore <low|medium|high|max | 0..100>
//   --water --cliffs --connectivity --veg --slopes --roads --highways <0..100>
//   --surface-density --wetness <0..100>
//   --terrain-wave <0..100>  optional terrain shape and relief variation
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
//   --render-preview <file> render the map just written to JPG or PNG
//   --help, --version
// ============================================================================

#include "pch.h"

#include <windows.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwchar>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "MapGen.h"
#include "MapGenControls.h"
#include "MapGenLighting.h"
#include "MapGenStateDump.h"
#include "MapRenderDraw.h"
#include "MapRenderIni.h"
#include "MapRenderScene.h"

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
    enum class RenderFormat { Jpeg, Png };

    struct Options
    {
        std::wstring out;          // empty = current directory
        std::wstring name;         // empty = timestamp
        MapType type = MapType::Multi;
        RmLandType land = RmLandType::Continent;
        int time = -1;             // roll when omitted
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
        bool randomSize = false;
        int water = -1;
        int cliffs = -1;
        int connectivity = -1;
        int vegetation = -1;
        int slopes = -1;
        int roads = -1;
        int highways = -1;
        int surfaceDensity = MapGenControls::DefaultSurfaceDensity;
        int wetness = MapGenControls::DefaultWetness;
        int terrainWavePercent = MapGenControls::DefaultTerrainWavePercent;
        int tech = -1;             // 0/1, -1 = leave
        int orePercent = -1;       // 0..100 when --ore was a number

        uint32_t seed = 0;         // 0 = one per run
        uint32_t mapSeed = 0;      // 0 = the retail constant
        uint32_t userSeed = 0;     // editor-style single seed
        bool userSeedSet = false;

        std::wstring statePath;    // empty = no .state dump
        std::wstring jsonPath;     // empty = no report
        bool progress = false;
        std::wstring radar;        // empty = no picture

        std::wstring renderMap;
        std::wstring renderOutput;
        std::wstring renderPreview;
        std::wstring gameRoot;
        std::wstring fa2Root;
        std::wstring renderState;
        bool wantPreview = false;
        RenderFormat renderFormat = RenderFormat::Jpeg;
        bool renderFullMap = false;
        bool emphasizeOre = false;
        bool markPlayers = false;
        bool frameMode = false;
        mrender::RendererLighting renderLighting = mrender::RendererLighting::Normal;
        int lamps = 1;
        bool help = false;
        bool version = false;
    };

    const wchar_t* const kUsage =
        L"MapGeneratorCli - generate or render a map\n"
        L"\n"
        L"  --out <dir>            output directory (default: current directory)\n"
        L"  --name, --label <file> file name inside --out (default rmg_<timestamp>)\n"
        L"  --type <single|multi>  single = .map, multi = .yrm (default multi)\n"
        L"  --land <name>          archipelago | continent | team-continent | inland | mountain\n"
        L"  --time <name>          morning | afternoon | dusk | night (default: rolled)\n"
        L"  --theater <name>       temperate | snow\n"
        L"  --size <name>          small | medium | large | huge\n"
        L"  --width <n> --height <n>  full map dimensions, each >= 12 and sum < 512\n"
        L"  --random-size          size for player starts or roll each dimension from 60 to 200 with zero players\n"
        L"  --players <0..8>\n"
        L"  --ore <name|0..100>    low | medium | high | max, or the slider's percent\n"
        L"  --water --cliffs --connectivity --veg --slopes --roads --highways <0..100>\n"
        L"  --surface-density --wetness <0..100> (default: 50 each)\n"
        L"  --terrain-wave <0..100> cliff and shoreline variation (default: 50)\n"
        L"  --tech <0|1>\n"
        L"  --start-area <cells>   minimum 36 unless --players is 0\n"
        L"  --user-seed <n>        one seed -> the global and map seeds (editor style)\n"
        L"  --seed <n>             global seed, 0 = one per run\n"
        L"  --map-seed <n>         terrain seed, 0 = the retail constant\n"
        L"  --state <file>         also write the renderer's .state dump\n"
        L"  --json <file>          also write the report (audit, stats)\n"
        L"  --save-map             accepted for the editor call shape; always writes\n"
        L"  --progress             emit PROGRESS records for a caller with a bar\n"
        L"  --radar <png>          also write the radar frame\n"
        L"  --render-preview <file> render the generated map to .jpg or .png\n"
        L"  --render-map <map>     render an existing map next to it\n"
        L"  --render-output <file> output path for --render-map (.jpg or .png)\n"
        L"  --render-format <jpg|png> image format (default: jpg; also --jpg or --png)\n"
        L"  --render-size <full|localsize>  render extent (default LocalSize)\n"
        L"  --emphasize-ore        tint ore and gem cells\n"
        L"  --mark-players         mark player starting positions\n"
        L"  --frame-mode           framework TMPs, bridges, ore and player regions\n"
        L"  --fa2-root <dir>       editor configuration and framework archives\n"
        L"  --game-root <dir>      game files (default: editor's FinalAlert.ini)\n"
        L"  --render-png <png>     lossless diagnostics for --render-map\n"
        L"  --render-state <file>  replay cell variants captured from FA2sp\n"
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

    std::optional<RenderFormat> ParseRenderFormat(const std::wstring& name)
    {
        if (EqualsIgnoreCase(name, L"jpg") || EqualsIgnoreCase(name, L"jpeg"))
            return RenderFormat::Jpeg;
        if (EqualsIgnoreCase(name, L"png"))
            return RenderFormat::Png;
        return std::nullopt;
    }

    bool ParseOptions(int argc, wchar_t** argv, Options& options, std::wstring& error)
    {
        std::optional<RenderFormat> requestedFormat;
        bool requirePngOutput = false;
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
            if (EqualsIgnoreCase(arg, L"--random-size"))
            {
                options.randomSize = true;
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
            else if (EqualsIgnoreCase(arg, L"--render-preview"))
            {
                if (!value(i, options.renderPreview))
                {
                    error = L"--render-preview needs an output path";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--render-map"))
            {
                if (!value(i, options.renderMap))
                {
                    error = L"--render-map needs a .yrm/.map path";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--render-output") || EqualsIgnoreCase(arg, L"--render-png"))
            {
                if (!value(i, options.renderOutput))
                {
                    error = arg + L" needs an output path";
                    return false;
                }
                requirePngOutput = EqualsIgnoreCase(arg, L"--render-png");
            }
            else if (EqualsIgnoreCase(arg, L"--render-format") ||
                     EqualsIgnoreCase(arg, L"--jpg") || EqualsIgnoreCase(arg, L"--png"))
            {
                if (EqualsIgnoreCase(arg, L"--render-format"))
                    value(i, text);
                else
                    text = arg.substr(2);
                requestedFormat = ParseRenderFormat(text);
                if (!requestedFormat)
                {
                    error = L"--render-format needs jpg or png";
                    return false;
                }
                options.wantPreview = true;
            }
            else if (EqualsIgnoreCase(arg, L"--render-state"))
            {
                if (!value(i, options.renderState))
                {
                    error = L"--render-state needs a cell state file";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--game-root"))
            {
                if (!value(i, options.gameRoot))
                {
                    error = L"--game-root needs a folder";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--fa2-root"))
            {
                if (!value(i, options.fa2Root))
                {
                    error = L"--fa2-root needs a folder";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--render-full") || EqualsIgnoreCase(arg, L"--render-local"))
            {
                options.renderFullMap = EqualsIgnoreCase(arg, L"--render-full");
                options.wantPreview = true;
            }
            else if (EqualsIgnoreCase(arg, L"--render-size"))
            {
                if (!value(i, text) || (!EqualsIgnoreCase(text, L"full") && !EqualsIgnoreCase(text, L"localsize")))
                {
                    error = L"--render-size needs full or localsize";
                    return false;
                }
                options.renderFullMap = EqualsIgnoreCase(text, L"full");
                options.wantPreview = true;
            }
            else if (EqualsIgnoreCase(arg, L"--emphasize-ore"))
                options.emphasizeOre = options.wantPreview = true;
            else if (EqualsIgnoreCase(arg, L"--mark-players"))
                options.markPlayers = options.wantPreview = true;
            else if (EqualsIgnoreCase(arg, L"--frame-mode"))
                options.frameMode = options.wantPreview = true;
            else if (EqualsIgnoreCase(arg, L"--render-lighting"))
            {
                using mrender::RendererLighting;
                if (!value(i, text))
                    text.clear();
                if (EqualsIgnoreCase(text, L"none"))
                    options.renderLighting = RendererLighting::None;
                else if (EqualsIgnoreCase(text, L"current"))
                    options.renderLighting = RendererLighting::Current;
                else if (EqualsIgnoreCase(text, L"storm"))
                    options.renderLighting = RendererLighting::LightningStorm;
                else if (EqualsIgnoreCase(text, L"dominator"))
                    options.renderLighting = RendererLighting::Dominator;
                else if (EqualsIgnoreCase(text, L"normal"))
                    options.renderLighting = RendererLighting::Normal;
                else
                {
                    error = L"--render-lighting needs current|none|normal|storm|dominator";
                    return false;
                }
            }
            else if (EqualsIgnoreCase(arg, L"--render-lamps"))
            {
                if (!value(i, text))
                {
                    error = L"--render-lamps needs 0|1|2";
                    return false;
                }
                options.lamps = _wtoi(text.c_str());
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
                     || EqualsIgnoreCase(arg, L"--roads") || EqualsIgnoreCase(arg, L"--highways")
                     || EqualsIgnoreCase(arg, L"--surface-density") || EqualsIgnoreCase(arg, L"--wetness")
                     || EqualsIgnoreCase(arg, L"--terrain-wave"))
            {
                int* target = EqualsIgnoreCase(arg, L"--water") ? &options.water
                    : EqualsIgnoreCase(arg, L"--cliffs") ? &options.cliffs
                    : EqualsIgnoreCase(arg, L"--connectivity") ? &options.connectivity
                    : (EqualsIgnoreCase(arg, L"--veg") || EqualsIgnoreCase(arg, L"--vegetation"))
                        ? &options.vegetation
                    : EqualsIgnoreCase(arg, L"--slopes") ? &options.slopes
                    : EqualsIgnoreCase(arg, L"--roads") ? &options.roads
                    : EqualsIgnoreCase(arg, L"--highways") ? &options.highways
                    : EqualsIgnoreCase(arg, L"--surface-density") ? &options.surfaceDensity
                    : EqualsIgnoreCase(arg, L"--wetness") ? &options.wetness
                    : &options.terrainWavePercent;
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

        if ((!options.renderOutput.empty() && options.renderMap.empty()) ||
            (!options.renderPreview.empty() && !options.renderMap.empty()))
        {
            error = L"use --render-preview to export a generated map or --render-map with --render-output";
            return false;
        }
        const auto& image = options.renderMap.empty() ? options.renderPreview : options.renderOutput;
        options.renderFormat = requestedFormat.value_or(RenderFormat::Jpeg);
        if (!image.empty())
        {
            const size_t dot = image.find_last_of(L'.');
            const size_t slash = image.find_last_of(L"\\/");
            const auto extension = dot != std::wstring::npos && (slash == std::wstring::npos || dot > slash)
                ? ParseRenderFormat(image.substr(dot + 1)) : std::nullopt;
            if (!extension)
            {
                error = L"render output must use .jpg, .jpeg, or .png";
                return false;
            }
            if ((requirePngOutput && *extension != RenderFormat::Png) ||
                (requestedFormat && requestedFormat != extension))
            {
                error = L"render format does not match the output extension";
                return false;
            }
            options.renderFormat = *extension;
        }

        if (options.renderMap.empty() && (options.width != 0 || options.height != 0))
        {
            if (options.width < 12 || options.height < 12)
            {
                error = L"--width and --height must both be at least 12 cells";
                return false;
            }
            if (options.width + static_cast<int64_t>(options.height) >= 512)
            {
                error = L"width and height must add up to less than 512 cells";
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

    // The folder holding MapGeneratorCli.exe - and, in the editor's layout, the
    // FinalAlert2YR.dat + FinalAlert.ini + fa2extra.mix the renderer reads.
    std::wstring ExeDirectory()
    {
        wchar_t buffer[MAX_PATH] = {};
        const DWORD length = ::GetModuleFileNameW(nullptr, buffer, MAX_PATH);
        std::wstring path = length ? std::wstring(buffer, length) : std::wstring();
        const size_t slash = path.find_last_of(L"\\/");
        return slash == std::wstring::npos ? std::wstring() : path.substr(0, slash);
    }

    std::wstring TimestampName(MapType type)
    {        SYSTEMTIME now = {};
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

    mrender::RenderOptions MakeRenderOptions(const Options& options, const std::wstring& map,
                                             const std::wstring& output)
    {
        mrender::RenderOptions render;
        render.mapPath = map;
        render.lossless = options.renderFormat == RenderFormat::Png;
        render.outputPath = output.empty()
            ? map.substr(0, HasExtension(map) ? map.find_last_of(L'.') : map.size())
                + (render.lossless ? L".png" : L".jpg")
            : output;
        render.statePath = options.renderState;
        render.fullMap = options.renderFullMap;
        render.frameMode = options.frameMode;
        render.markOres = options.emphasizeOre;
        render.markStartPositions = options.markPlayers;
        render.lighting = options.renderLighting;
        render.lamps = options.lamps;
        return render;
    }

    class AssetIniSource final : public RmIniSource
    {
    public:
        explicit AssetIniSource(mrender::AssetLayer& assets) : assets_(assets) {}

        bool HasIni(const char* file) const { return !Ini(file).SectionNames().empty(); }

        int GetInt(const char* file, const char* section, const char* key, int fallback) const override
        {
            return Ini(file).Int(section, key, fallback);
        }

        void GetString(const char* file, const char* section, const char* key, char* out, int size) const override
        {
            if (const auto* value = Ini(file).Get(section, key))
                strncpy_s(out, size, value->c_str(), _TRUNCATE);
        }

        void GetSectionNames(const char* file, std::vector<std::string>& out) const override
        {
            out = Ini(file).SectionNames();
        }

        int GetKeyList(const char* file, const char* section, char* out, int size) const override
        {
            size_t written = 0;
            if (const auto* entries = Ini(file).Entries(section))
                for (const auto& entry : *entries)
                {
                    const size_t length = entry.first.size() + 1;
                    if (written + length >= static_cast<size_t>(size))
                        break;
                    std::memcpy(out + written, entry.first.c_str(), length);
                    written += length;
                }
            out[written] = '\0';
            return static_cast<int>(written);
        }

        bool ReadTileFile(const char* name, std::vector<uint8_t>& data) const override
        {
            return assets_.ReadFile(name, data) && data.size() <= 16 * 1024 * 1024;
        }

    private:
        const mrender::IniFile& Ini(const char* file) const
        {
            auto [it, added] = documents_.try_emplace(mrender::IniFile::Upper(file));
            if (added)
            {
                std::string text;
                if (assets_.ReadIni(file, text))
                    it->second.Parse(text);
            }
            return it->second;
        }

        mrender::AssetLayer& assets_;
        mutable std::unordered_map<std::string, mrender::IniFile> documents_;
    };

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

    // A secondary output (--radar, --render-preview) may name a folder that does
    // not exist yet; the writers just open the file, so make it first.
    void EnsureFileDirectory(const std::wstring& path)
    {
        const size_t slash = path.find_last_of(L"\\/");
        if (slash == std::wstring::npos || slash == 0)
            return;
        MakeDirectory(path.substr(0, slash));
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
                     uint32_t userSeed, uint32_t globalSeed, uint32_t mapSeed, int64_t generationMs)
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
        out << "  \"generation_ms\": " << generationMs << ",\n";
        const auto& fallback = generation.fallback;
        if (fallback.mode != MapFallbackMode::None) {
            const auto& effective = map.GetEffectiveConfig();
            out << "  \"fallback\": {\"mode\": \"" << MapFallbackModeName(fallback.mode)
                << "\", \"stage\": \"" << MapGenerationStageName(fallback.rejectedStage)
                << "\", \"hard_errors\": " << fallback.hardErrors
                << ", \"reason\": \"" << JsonEscape(fallback.reason)
                << "\", \"effective\": {\"land\": \"" << Narrow(kLandNames[static_cast<int>(effective.landType)])
                << "\", \"map_seed\": " << generation.mapSeed << ", \"water\": " << map.GetWaterAmount()
                << ", \"cliffs\": " << effective.global.cliffDensity << ", \"roads\": " << effective.roadDensity
                << ", \"highways\": " << effective.highwayDensity << ", \"slopes\": " << effective.slopeDensity
                << ", \"surface_density\": " << effective.surfaceDensity << ", \"wetness\": " << effective.wetness
                << ", \"start_area\": " << effective.startingArea << ", \"players\": " << map.GetStartingPoints().size()
                << "}},\n";
        }
        out << "  \"params\": {\"land\": \"" << Narrow(kLandNames[static_cast<int>(options.land)])
            << "\", \"theater\": \"" << Narrow(kTheaterNames[options.theater])
            << "\", \"time\": \"" << Narrow(kTimeNames[options.time])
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
            << ", \"surface_density\": " << config.surfaceDensity << ", \"wetness\": " << config.wetness
            << ", \"terrain_wave\": " << config.terrainWavePercent / 100.
            << ", \"terrain_wave_percent\": " << config.terrainWavePercent
            << ", \"cliff_wave\": " << config.CliffWave()
            << ", \"water_wave\": " << config.WaterWave()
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
        const auto& footprint = map.GetPrimaryIslandFootprint();
        if (footprint.visibleCells)
            out << "  \"primary_islands\": {\"visible_cells\": " << footprint.visibleCells
                << ", \"target_cells\": " << footprint.targetCells << ", \"cells\": " << footprint.cells << "},\n";
        const auto writeCourse = [&](const std::vector<MapGenConnections::XY>& stations) {
            out << '[';
            for (size_t i = 0; i < stations.size(); ++i) {
                if (i) out << ',';
                out << '[' << stations[i].first << ',' << stations[i].second << ']';
            }
            out << ']';
        };
        const auto& courses = map.GetRiverCourses();
        const auto& tributaries = map.GetTributaryCourses();
        out << "  \"river_courses\": {\"main\":[";
        for (size_t i = 0; i < courses.size(); ++i) {
            if (i) out << ',';
            writeCourse(courses[i].stations);
        }
        out << "],\"tributaries\":[";
        for (size_t i = 0; i < tributaries.size(); ++i) {
            if (i) out << ',';
            writeCourse(tributaries[i]);
        }
        out << "]},\n";
        out << "  \"tech_buildings\": [";
        bool firstTech = true;
        for (const auto& structure : map.GetStructures()) {
            if (structure.purpose != MapStructurePurpose::NeutralTech) continue;
            if (!firstTech) out << ',';
            firstTech = false;
            out << "{\"type\":\"" << JsonEscape(structure.typeName) << "\",\"x\":" << structure.coords.X
                << ",\"y\":" << structure.coords.Y << ",\"player_mask\":" << unsigned(structure.techPlayers) << '}';
        }
        out << "],\n";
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
    constexpr double kMinimumStartingShare = 0.10;
    constexpr double kMaximumStartingShare = 0.40;
    constexpr double kStartingShareTolerance = 0.01;
    constexpr int kStartingShareBands = 6;

    int StartingShareBand(double share)
    {
        if (share < kMinimumStartingShare || share > kMaximumStartingShare)
            return -1;
        const double minimumPercent = 100.0 * kMinimumStartingShare;
        const double bandWidth = (100.0 * kMaximumStartingShare - minimumPercent) / kStartingShareBands;
        return (std::min)(kStartingShareBands - 1, static_cast<int>((100.0 * share - minimumPercent) / bandWidth));
    }

    // The island generator budgets 35–55% of the visible diamond to its
    // primary islands. Inland water uses the density curve over the whole
    // diamond. Apply that fraction to the playable portion for sizing.
    double EstimateVisibleLand(const MapGenConfig& cfg, const MapSizeResult& size)
    {
        const int visible = size.VisibleCellCount();
        if (UsesIslandWaterLayout(cfg.landType)) {
            const PrimaryIslandFootprint footprint{visible};
            return (footprint.MinimumCells() + footprint.MaximumCells()) / 2.0;
        }
        return visible * (1.0 - MapGenControls::WaterFraction(cfg.waterAmount));
    }

    MapSizeResult ChooseMapExtent(const MapGenConfig& cfg, double landTarget, double aspect,
                                  int minimumVisibleSide = 0,
                                  const std::vector<std::pair<int, int>>& tried = {})
    {
        constexpr int minimumDimension = 12;
        constexpr int maximumDimensionSum = 511;
        const int minWidth = (std::max)(minimumDimension, minimumVisibleSide + 4);
        const int minHeight = (std::max)(minimumDimension, minimumVisibleSide + (std::min)(12, minimumVisibleSide));
        auto best = MapSizeResult::FromExtent(minWidth, minHeight);
        double bestDistance = std::numeric_limits<double>::infinity();
        for (int width = minWidth; width <= maximumDimensionSum - minHeight; ++width) {
            const int visibleHeight = static_cast<int>(std::lround((width - 4) / aspect));
            const int preferredHeight = (std::max)(minHeight, visibleHeight + (std::min)(12, visibleHeight));
            if (width + preferredHeight - 1 > maximumDimensionSum)
                break;
            // Give the integer grid a little room to fit the sampled ratio.
            for (const int offset : {0, -1, 1}) {
                const int height = preferredHeight + offset;
                if (height < minHeight || width + height > maximumDimensionSum
                    || std::find(tried.begin(), tried.end(), std::pair{width, height}) != tried.end())
                    continue;
                const auto size = MapSizeResult::FromExtent(width, height);
                const double distance = std::abs(EstimateVisibleLand(cfg, size) - landTarget);
                if (distance < bestDistance) {
                    best = size;
                    bestDistance = distance;
                }
            }
        }
        return best;
    }

    struct VisibleLandArea
    {
        int visible = 0;
        int land = 0;
        int starts = 0;

        double Share() const { return land > 0 ? static_cast<double>(starts) / land : 0.0; }
    };

    VisibleLandArea MeasureVisibleLand(const RandomMapGenerator& map)
    {
        VisibleLandArea area;
        const auto scene = map.CaptureTerrainConnections(false, false);
        for (const auto& [at, cell] : scene.cells) {
            if (map.PrimaryIslandEdgeDistance(at) <= 0)
                continue;
            ++area.visible;
            area.land += MapGenConnections::IsDryIslandCell(scene, cell)
                && !MapGenConnections::IsWetSurface(scene, cell);
        }
        for (const auto& start : map.GetStartingAreas())
            area.starts += static_cast<int>(start.size());
        return area;
    }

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

    std::string failure;
    auto& assets = mrender::AssetLayer::Get();
    if (!assets.Configure(options.fa2Root.empty() ? ExeDirectory() : options.fa2Root, options.gameRoot, &failure))
    {
        Emit("ERROR " + OneLine(failure));
        return 2;
    }

    if (!options.renderMap.empty())
    {
        const auto render = MakeRenderOptions(options, options.renderMap, options.renderOutput);
        EnsureFileDirectory(render.outputPath);
        if (!mrender::RenderMap(render, &failure))
        {
            Emit("ERROR render failed: " + OneLine(failure));
            return 1;
        }
        Emit("RENDER " + Narrow(render.outputPath));
        return 0;
    }

    AssetIniSource iniSource(assets);
    if (!iniSource.HasIni("rulesmd.ini") ||
        !iniSource.HasIni(options.theater == 1 ? "snowmd.ini" : "temperatmd.ini"))
    {
        Emit("ERROR game assets lack rulesmd.ini or the selected theater INI (check --game-root)");
        return 2;
    }
    RandomMapGenerator::s_iniSource = &iniSource;
    RandomMapGenerator::s_bLoadRmgmdIni = true;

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

    auto selectedMap = std::make_unique<RandomMapGenerator>();
    selectedMap->ReInitMapData();

    // A diagnostic build writes its rmg_diag.log here; a shipping build has no
    // writer to place. Set before the first call into the generator either way.
    selectedMap->SetOutputDir(options.out);

    // The editor fixes ore and vegetation before rolling, so a slider value has
    // to reach the settings as well as the config.
    if (options.orePercent >= 0 || options.vegetation >= 0)
    {
        RMGSettings settings = selectedMap->GetSettings();
        if (options.orePercent >= 0)
            settings.MinTiberium = settings.MaxTiberium = options.orePercent * 55 / 2;
        if (options.vegetation >= 0)
        {
            settings.VegetationMinimums.assign(5, options.vegetation);
            settings.VegetationMaximums.assign(5, options.vegetation);
        }
        selectedMap->SetSettings(settings);
    }

    MapGenConfig config = {};
    config.landType = options.land;
    config.theater = options.theater;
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
    config.global = selectedMap->RollGlobalOptions(seed);
    config.randomSeed = static_cast<uint32_t>(config.global.seed04C);
    config.mapRngSeed = options.mapSeed;
    config.waterAmount = config.global.waterAmount;
    if (options.time < 0)
        options.time = MapGenLighting::RollTimeOfDay(config.mapRngSeed, config.randomSeed);
    config.timeOfDay = options.time;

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
    config.surfaceDensity = options.surfaceDensity;
    config.wetness = options.wetness;
    config.terrainWavePercent = options.terrainWavePercent;
    if (options.water >= 0)
    {
        config.waterAmount = MapGenControls::Percent(options.water);
        config.global.waterAmount = config.waterAmount;
    }

    const bool sizeForStarts = options.randomSize && config.playerCount > 0;
    const int64_t requestedStarts = int64_t{config.playerCount} * config.startingArea;
    double aspect = 1.0;
    double targetShare = 0.0;
    double landTarget = 0;
    if (options.randomSize)
    {
        std::mt19937 rng(userSeed ^ 0x73697A65u);
        if (sizeForStarts)
        {
            targetShare = std::uniform_real_distribution<double>(kMinimumStartingShare, kMaximumStartingShare)(rng);
            aspect = std::uniform_real_distribution<double>(0.85, 1.25)(rng);
            landTarget = requestedStarts / targetShare;
            const auto size = ChooseMapExtent(config, landTarget, aspect);
            options.width = config.overrideMapWidth = size.mapWidth;
            options.height = config.overrideMapHeight = size.mapHeight;
            Emit("SIZE target-share=" + std::to_string(targetShare));
        }
        else
        {
            std::uniform_int_distribution<int> dimension(60, 200);
            options.width = config.overrideMapWidth = dimension(rng);
            options.height = config.overrideMapHeight = dimension(rng);
        }
    }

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
             + " highway=" + std::to_string(config.highwayDensity)
             + " width=" + std::to_string(options.width) + " height=" + std::to_string(options.height)
             + " water=" + std::to_string(config.waterAmount) + " cliffs=" + std::to_string(config.global.cliffDensity)
             + " connectivity=" + std::to_string(config.connectivity) + " veg=" + std::to_string(options.vegetation)
             + " effective-veg=" + std::to_string(config.effectiveVegetation >= 0 ? config.effectiveVegetation : config.global.vegetation)
             + " roads=" + std::to_string(config.roadDensity) + " slopes=" + std::to_string(config.slopeDensity)
             + " surface-density=" + std::to_string(config.surfaceDensity) + " wetness=" + std::to_string(config.wetness)
             + " terrain-wave=" + std::to_string(config.terrainWavePercent)
             + " tech=" + std::to_string(config.withTechBuildings ? 1 : 0));
        Emit("PARAM seed=" + std::to_string(seed) + " map-seed=" + std::to_string(options.mapSeed)
             + " user-seed=" + std::to_string(userSeed));
    }

    ProgressState progress;
    progress.enabled = options.progress;
    MapGenerationOptions generationOptions;
    generationOptions.allowFallbackResize = options.width == 0 && options.height == 0;
    const auto generate = [&](RandomMapGenerator& map, const MapGenConfig& cfg) {
        map.SetProgressSink(OnProgress, &progress);
        auto result = map.GenerateMap(cfg, generationOptions);
        map.SetProgressSink(nullptr, nullptr);
        return result;
    };
    const auto generationStarted = std::chrono::steady_clock::now();
    auto generation = generate(*selectedMap, config);
    std::optional<VisibleLandArea> coverage;
    if (sizeForStarts)
    {
        if (generation.Succeeded())
            coverage = MeasureVisibleLand(*selectedMap);
        const int targetBand = StartingShareBand(targetShare);
        const auto inSampledBand = [&](const VisibleLandArea& area) {
            return StartingShareBand(area.Share()) == targetBand;
        };
        const auto keepsRequestedTerrain = [&](const RandomMapGenerator& map) {
            return map.GetEffectiveConfig().landType == config.landType
                && map.GetWaterAmount() == config.waterAmount;
        };
        const auto rank = [&](const VisibleLandArea& area, const RandomMapGenerator& map) {
            return std::tuple{area.starts, keepsRequestedTerrain(map),
                              inSampledBand(area), -std::abs(area.Share() - targetShare)};
        };
        const auto correctedLandTarget = [&](const VisibleLandArea& measured, const MapSizeResult& size) {
            return landTarget * EstimateVisibleLand(config, size) / (std::max)(1, measured.land);
        };
        const auto rejectedCapacity = [](const MapGenerationResult& result) {
            return result.audit.Count("starting_area_capacity") || result.audit.Count("primary_island_coverage")
                || result.fallback.reason.find("starting_area_capacity") != std::string::npos;
        };
        struct MeasuredExtent {
            int land;
            MapSizeResult size;
        };
        std::optional<MeasuredExtent> belowTarget, aboveTarget;
        double calibratedTarget = coverage ? correctedLandTarget(*coverage, selectedMap->GetSize()) : landTarget;
        const auto recordMeasurement = [&](const VisibleLandArea& area, const RandomMapGenerator& map) {
            if (area.starts < requestedStarts || !keepsRequestedTerrain(map))
                return;
            const MeasuredExtent measured{area.land, map.GetSize()};
            calibratedTarget = correctedLandTarget(area, measured.size);
            if (measured.land < landTarget) {
                if (!belowTarget || measured.land > belowTarget->land)
                    belowTarget = measured;
            } else if (!aboveTarget || measured.land < aboveTarget->land) {
                aboveTarget = measured;
            }
        };
        if (coverage)
            recordMeasurement(*coverage, *selectedMap);

        double roomEstimate = 0.0;
        std::vector<std::pair<int, int>> tried{{options.width, options.height}};
        // Calibrate the dimensions to the same draw. Favor the sampled band
        // even near its boundary so accepted candidates follow the draw.
        for (int attempt = 0; attempt < 4; ++attempt)
        {
            const bool needsRoom = rejectedCapacity(generation) || (coverage && coverage->starts < requestedStarts);
            if (!needsRoom && (!coverage || (inSampledBand(*coverage)
                && (attempt >= 2 || std::abs(coverage->Share() - targetShare) <= kStartingShareTolerance))))
                break;
            const bool canInterpolate = !needsRoom && belowTarget && aboveTarget;
            if (attempt == 3 && !canInterpolate)
                break;

            const auto& currentSize = selectedMap->GetSize();
            const double estimate = EstimateVisibleLand(config, currentSize);
            double correctedTarget = (std::max)(roomEstimate,
                needsRoom ? estimate * (attempt == 0 ? 1.8 : 2.2) : calibratedTarget);
            // Compact ocean maps need room for separate starts and sea lanes.
            const int minIslandSide = needsRoom && UsesIslandWaterLayout(config.landType)
                ? 16 * static_cast<int>(std::ceil(std::sqrt(2.0 * config.playerCount))) : 0;
            double retryAspect = attempt == 2 ? aspect + (aspect < 1.05 ? 0.15 : -0.15) : aspect;
            if (canInterpolate)
            {
                // Two fully playable maps bracket the needed dry land.
                const double fraction = (landTarget - belowTarget->land) / (aboveTarget->land - belowTarget->land);
                const double lowEstimate = EstimateVisibleLand(config, belowTarget->size);
                const double highEstimate = EstimateVisibleLand(config, aboveTarget->size);
                correctedTarget = lowEstimate + fraction * (highEstimate - lowEstimate);
                const auto& nearby = fraction < 0.5 ? belowTarget->size : aboveTarget->size;
                retryAspect = static_cast<double>(nearby.width) / nearby.height;
            }
            const auto size = ChooseMapExtent(config, correctedTarget, retryAspect, minIslandSide, tried);
            if (needsRoom && size.VisibleCellCount() <= currentSize.VisibleCellCount())
                break;
            tried.emplace_back(size.mapWidth, size.mapHeight);
            auto retryConfig = config;
            retryConfig.overrideMapWidth = size.mapWidth;
            retryConfig.overrideMapHeight = size.mapHeight;
            Emit("SIZE retry width=" + std::to_string(size.mapWidth) + " height=" + std::to_string(size.mapHeight));
            auto retryMap = std::make_unique<RandomMapGenerator>();
            retryMap->SetSettings(selectedMap->GetSettings());
            retryMap->SetOutputDir(options.out);
            auto retry = generate(*retryMap, retryConfig);
            if (rejectedCapacity(retry))
            {
                // Keep this feedback even if the smaller start regions
                // disqualify the candidate from being saved.
                roomEstimate = (std::max)(roomEstimate, 1.15 * EstimateVisibleLand(config, size));
            }
            if (!retry.Succeeded())
                continue;
            const auto measured = MeasureVisibleLand(*retryMap);
            recordMeasurement(measured, *retryMap);
            if (coverage && rank(measured, *retryMap) <= rank(*coverage, *selectedMap))
                continue;
            options.width = size.mapWidth;
            options.height = size.mapHeight;
            config = retryConfig;
            generation = std::move(retry);
            coverage = measured;
            selectedMap = std::move(retryMap);
        }
    }
    auto& map = *selectedMap;
    const auto generationMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - generationStarted).count();
    Emit("TIMING generation-ms=" + std::to_string(generationMs));

    const std::wstring mapPath = JoinPath(options.out, options.name);
    const MapExportParameters exportParameters{seed, userSeed, options.orePercent,
                                                options.vegetation, options.userSeedSet};

    if (!generation.Succeeded())
    {
        // Keep the rejected terrain for the renderer and for a bug report: the
        // caller asked for a state/report path, so it gets the broken map under
        // the "-rejected" name instead of nothing.
        if (!options.statePath.empty())
            TerrainConnectionTool::WriteConnectionState(map, RejectedPath(options.statePath, L"-rejected"));
        if (!options.jsonPath.empty())
            WriteReport(RejectedPath(options.jsonPath, L"-rejected.audit"), options, config, map,
                        generation, userSeed, seed, options.mapSeed, generationMs);
        if (!options.statePath.empty() || !options.jsonPath.empty())
            map.SaveMapFile(RejectedPath(mapPath, L"-rejected").c_str(), &exportParameters);

        char line[64] = {};
        std::snprintf(line, sizeof(line), "RESULT failed stage=%s hard=%d exit=1 reason=",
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

    if (!map.SaveMapFile(mapPath.c_str(), &exportParameters))
    {
        char line[64] = {};
        std::snprintf(line, sizeof(line), "RESULT failed stage=save hard=0 exit=1 reason=");
        Emit(line + OneLine("could not write " + Narrow(mapPath)));
        return 1;
    }

    Emit("OUT " + Narrow(mapPath));
    if (generation.fallback.mode != MapFallbackMode::None) {
        const auto& recovered = generation.fallback;
        const auto& effective = map.GetEffectiveConfig();
        Emit(std::string("FALLBACK mode=") + MapFallbackModeName(recovered.mode)
             + " stage=" + MapGenerationStageName(recovered.rejectedStage)
             + " hard=" + std::to_string(recovered.hardErrors)
             + " map-seed=" + std::to_string(generation.mapSeed)
             + " water=" + std::to_string(map.GetWaterAmount())
             + " highways=" + std::to_string(effective.highwayDensity)
             + " start-area=" + std::to_string(effective.startingArea)
             + " reason=" + OneLine(recovered.reason));
    }

    if (options.wantPreview || !options.renderPreview.empty())
    {
        const auto render = MakeRenderOptions(options, mapPath, options.renderPreview);
        EnsureFileDirectory(render.outputPath);
        if (mrender::RenderMap(render, &failure))
            Emit("PREVIEW " + Narrow(render.outputPath));
        else
            Emit("WARN preview render failed: " + OneLine(failure));
    }

    if (!options.statePath.empty())
    {
        if (TerrainConnectionTool::WriteConnectionState(map, options.statePath))
            Emit("STATE " + Narrow(options.statePath));
        else
            Emit("WARN could not write the state dump");
    }
    if (!options.jsonPath.empty())
    {
        if (WriteReport(options.jsonPath, options, config, map, generation, userSeed, seed, options.mapSeed, generationMs))
            Emit("REPORT " + Narrow(options.jsonPath));
        else
            Emit("WARN could not write the report");
    }

    for (const auto& issue : generation.audit.issues) {
        if (issue.hard) continue;
        const bool shore = issue.code.compare(0,6,"shore_") == 0;
        const bool cliff = issue.code.compare(0,6,"cliff_") == 0 || issue.code == "sparse_corner_clearance";
        // New audit advisories are visible in the log by default. Keep the
        // existing shore and cliff prefixes consumed by the GUI.
        const char* category = shore ? "WARN shore-quality code=" :
            cliff ? "WARN cliff-quality code=" : "WARN terrain-quality code=";
        Emit(std::string(category) + issue.code + " x=" + std::to_string(issue.x)
             + " y=" + std::to_string(issue.y) + " actual=" + std::to_string(issue.actual)
             + " limit=" + std::to_string(issue.expected)
             + (shore ? " slot=" + std::to_string(map.ShoreSlot(issue.tile)) : " tile=" + std::to_string(issue.tile)));
    }

    const TerrainAuditStats& stats = map.GetTerrainAuditStats();
    if (coverage) {
        const auto& area = *coverage;
        Emit("AREA visible=" + std::to_string(area.visible) + " land=" + std::to_string(area.land)
             + " starts=" + std::to_string(area.starts) + " share=" + std::to_string(area.Share()));
    }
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
            "RESULT ok attempt=%d terrain=%s water=%d width=%d height=%d fallback=%s exit=0",
            generation.terrainAttempt, TerrainBranchName(generation.terrain),
            map.GetWaterAmount(), mapSize.mapWidth, mapSize.mapHeight, MapFallbackModeName(generation.fallback.mode));
        Emit(line);
    }
    return 0;
}
