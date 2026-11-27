// ============================================================================
// MapRenderLoad.cpp - "data in": the .yrm/.map loader and the theatre tile db.
//
// The format knowledge here comes from three places, all checked against the
// real maps:
//   * the engine's own map writer/reader as documented in
//     MapGenerator\MapGenerator\MapGenMapFile.cpp (the 11-byte IsoMapPack5
//     record, the 512x512 overlay plane, the object section field order);
//   * FA2sp's object parsers (FA2sp\Ext\CMapData\Body.cpp:383-516,
//     2029-2160) - Structures/Units/Aircraft/Infantry field indices and
//     Miscs::GetColorRef's house colour rules (FA2sp\Miscs\Hooks.BugFixes.cpp:33);
//   * the Westwood editor source in Release\CNC_TS_and_RA2_Mission_Editor\
//     MissionEditor\Loading.cpp (CLoading::InitTMPs / LoadTile) for the tile
//     table walk, plus FA2sp\Miscs\Hooks.INI.cpp:703-823 for the
//     fa2extra_<name> overlay and the NewMarbleMadness section synthesis.
//
// Coordinate conventions (all verified against the reference render):
//   .yrm record (fx, fy)  ->  editor cell (eX, eY) = (fy, fx).
//   [Structures]/[Units]/[Aircraft]/[Infantry] field 3 is the editor Y (row)
//   and field 4 the editor X (column).
//   [Terrain]/[CellTags]/[Waypoints] keys are packed as eY + 1000 * eX, i.e.
//   cell X = key / 1000 and cell Y = key % 1000.
//   OverlayPack is a 512x512 plane indexed eX * 512 + eY (0xFF = no overlay).
//
// Set RMG_RENDER_DEBUG=1 to append a diagnostic block to maprender.log next
// to the executable and to write maprender-assets.txt (the archive stack and
// the resolved source of every tile name).
// ============================================================================

#include "pch.h"

#include "MapRenderIni.h"
#include "Host/ExtConfigs.h"
#include "MapRenderModel.h"
#include "MapRenderScene.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

// windows.h defines min/max as macros; the templates below need the real ones.
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif
// NOMINMAX guard

namespace mrender
{
namespace
{
// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------
bool DebugEnabled()
{
    static const bool enabled = []() {
        wchar_t buffer[8] = {};
        const DWORD length = ::GetEnvironmentVariableW(L"RMG_RENDER_DEBUG", buffer, 8);
        return length > 0 && buffer[0] == L'1';
    }();
    return enabled;
}

void Log(const char* format, ...)
{
    if (!DebugEnabled())
        return;
    wchar_t module[MAX_PATH] = {};
    if (::GetModuleFileNameW(nullptr, module, MAX_PATH) == 0)
        return;
    wchar_t* slash = wcsrchr(module, L'\\');
    if (!slash)
        return;
    slash[1] = 0;
    wcscat_s(module, L"maprender.log");
    FILE* file = nullptr;
    if (_wfopen_s(&file, module, L"a") != 0 || !file)
        return;
    va_list args;
    va_start(args, format);
    vfprintf(file, format, args);
    va_end(args);
    fputc('\n', file);
    fclose(file);
}

std::wstring DiagnosticsPath(const wchar_t* name)
{
    wchar_t module[MAX_PATH] = {};
    if (::GetModuleFileNameW(nullptr, module, MAX_PATH) == 0)
        return std::wstring(name);
    wchar_t* slash = wcsrchr(module, L'\\');
    if (!slash)
        return std::wstring(name);
    slash[1] = 0;
    return std::wstring(module) + name;
}

// ---------------------------------------------------------------------------
// Reads
// ---------------------------------------------------------------------------
// Narrow (ANSI) path -> wide.  RenderOptions carries the generator's own data
// folders as narrow strings because that is how the CLI parses arguments.
std::wstring WidenPath(const std::string& text)
{
    if (text.empty())
        return std::wstring();
    const int length = ::MultiByteToWideChar(CP_ACP, 0, text.c_str(), -1, nullptr, 0);
    if (length <= 1)
        return std::wstring();
    std::vector<wchar_t> buffer(static_cast<size_t>(length));
    if (::MultiByteToWideChar(CP_ACP, 0, text.c_str(), -1, buffer.data(), length) != length)
        return std::wstring();
    return std::wstring(buffer.data(), buffer.size() - 1);
}

// Wide path -> narrow for the log (the opposite of WidenPath above).
std::string NarrowPath(const std::wstring& text)
{
    if (text.empty())
        return std::string();
    const int length = ::WideCharToMultiByte(CP_ACP, 0, text.c_str(), -1, nullptr, 0, nullptr, nullptr);
    if (length <= 1)
        return std::string();
    std::string out(static_cast<size_t>(length - 1), '\0');
    ::WideCharToMultiByte(CP_ACP, 0, text.c_str(), -1, &out[0], length, nullptr, nullptr);
    return out;
}

bool ReadWholeFileAt(const std::wstring& path, std::vector<uint8_t>& out)
{
    out.clear();
    FILE* file = nullptr;
    if (_wfopen_s(&file, path.c_str(), L"rb") != 0 || !file)
        return false;
    _fseeki64(file, 0, SEEK_END);
    const int64_t size = _ftelli64(file);
    if (size <= 0)
    {
        fclose(file);
        return false;
    }
    _fseeki64(file, 0, SEEK_SET);
    out.resize(static_cast<size_t>(size));
    const size_t got = fread(out.data(), 1, out.size(), file);
    fclose(file);
    if (got != out.size())
    {
        out.clear();
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// base64 (the numbered-key INI values are 70-character base64 chunks)
// ---------------------------------------------------------------------------
bool DecodeBase64(std::string_view text, std::vector<uint8_t>& out)
{
    out.clear();
    out.reserve(text.size() / 4 * 3 + 3);
    uint32_t accumulator = 0;
    int bits = 0;
    for (char c : text)
    {
        int value = -1;
        if (c >= 'A' && c <= 'Z')
            value = c - 'A';
        else if (c >= 'a' && c <= 'z')
            value = c - 'a' + 26;
        else if (c >= '0' && c <= '9')
            value = c - '0' + 52;
        else if (c == '+')
            value = 62;
        else if (c == '/')
            value = 63;
        else if (c == '=' || c == '\r' || c == '\n' || c == ' ' || c == '\t')
            continue;
        else
            return false;
        accumulator = (accumulator << 6) | static_cast<uint32_t>(value);
        bits += 6;
        if (bits >= 8)
        {
            bits -= 8;
            out.push_back(static_cast<uint8_t>((accumulator >> bits) & 0xFF));
        }
    }
    return true;
}

// Collects "<section>"'s numbered keys in numeric order and base64-decodes the
// concatenation.  Returns false when the section is absent.
bool ReadPackedSection(const IniFile& ini, const char* section, std::vector<uint8_t>& out)
{
    const auto* entries = ini.Entries(section);
    if (!entries)
        return false;
    std::vector<std::pair<int, std::string>> parts;
    parts.reserve(entries->size());
    for (const auto& entry : *entries)
    {
        const int index = std::atoi(entry.first.c_str());
        parts.emplace_back(index, entry.second);
    }
    std::sort(parts.begin(), parts.end(),
              [](const std::pair<int, std::string>& a, const std::pair<int, std::string>& b) {
                  return a.first < b.first;
              });
    std::string joined;
    for (const auto& part : parts)
        joined += part.second;
    return DecodeBase64(joined, out);
}

// ---------------------------------------------------------------------------
// LZO1X-1 decompressor (port of MapGenerator\Tools\CheckTerrain.py:lzo1x)
// ---------------------------------------------------------------------------
class LzoReader
{
public:
    LzoReader(const uint8_t* data, size_t size, size_t expected)
        : data_(data), size_(size), expected_(expected)
    {
    }

    bool Run(std::vector<uint8_t>& out)
    {
        out.clear();
        if (!Read(first_))
            return false;
        bool stateMain = true;
        bool stateFirst = false;
        bool stateMatch = false;
        uint8_t token = 0;
        if (first_ > 17)
        {
            const size_t count = first_ - 17;
            if (!Literals(out, count))
                return false;
            if (!Read(token))
                return false;
            stateMain = false;
            if (count < 4)
                stateMatch = true;
            else
                stateFirst = true;
        }
        else
        {
            pos_ = 0;
        }

        for (;;)
        {
            if (stateMain)
            {
                if (!Read(token))
                    return false;
                if (token < 16)
                {
                    size_t count = token;
                    if (token == 0 && !Extended(15, count))
                        return false;
                    if (!Literals(out, count + 3))
                        return false;
                    if (!Read(token))
                        return false;
                    stateMain = false;
                    stateMatch = false;
                    stateFirst = true;
                }
                else
                {
                    stateMain = false;
                    stateMatch = true;
                }
            }
            if (stateFirst)
            {
                stateFirst = false;
                if (token < 16)
                {
                    uint8_t high = 0;
                    if (!Read(high))
                        return false;
                    if (!Copy(out, 1 + 0x800 + (token >> 2) + (static_cast<size_t>(high) << 2), 3))
                        return false;
                }
                else
                {
                    stateMatch = true;
                }
            }
            if (stateMatch)
            {
                stateMatch = false;
                if (token < 16)
                {
                    uint8_t high = 0;
                    if (!Read(high))
                        return false;
                    if (!Copy(out, 1 + (token >> 2) + (static_cast<size_t>(high) << 2), 2))
                        return false;
                }
                else if (token >= 64)
                {
                    uint8_t high = 0;
                    if (!Read(high))
                        return false;
                    if (!Copy(out, 1 + ((token >> 2) & 7) + (static_cast<size_t>(high) << 3), (token >> 5) + 1))
                        return false;
                }
                else if (token >= 32)
                {
                    size_t count = token & 31;
                    if (count == 0 && !Extended(31, count))
                        return false;
                    uint8_t low = 0;
                    uint8_t high = 0;
                    if (!Read(low) || !Read(high))
                        return false;
                    if (!Copy(out, 1 + (low >> 2) + (static_cast<size_t>(high) << 6), count + 2))
                        return false;
                }
                else
                {
                    const size_t high = static_cast<size_t>(token & 8) << 11;
                    size_t count = token & 7;
                    if (count == 0 && !Extended(7, count))
                        return false;
                    uint8_t low = 0;
                    uint8_t upper = 0;
                    if (!Read(low) || !Read(upper))
                        return false;
                    const size_t distance = high + (low >> 2) + (static_cast<size_t>(upper) << 6);
                    if (distance == 0)
                        return count == 1 && pos_ == size_ && out.size() == expected_;
                    if (!Copy(out, distance + 0x4000, count + 2))
                        return false;
                }
            }
            // "done": the low two bits of the byte before the last operand hold
            // the trailing literal count.
            const size_t trailing = (pos_ >= 2 ? data_[pos_ - 2] : 0) & 3;
            if (trailing)
            {
                if (!Literals(out, trailing))
                    return false;
                if (!Read(token))
                    return false;
                stateMain = false;
                stateFirst = false;
                stateMatch = true;
            }
            else
            {
                stateMain = true;
            }
        }
    }

private:
    bool Read(uint8_t& value)
    {
        if (pos_ >= size_)
            return false;
        value = data_[pos_++];
        return true;
    }

    bool Literals(std::vector<uint8_t>& out, size_t count)
    {
        if (pos_ + count > size_ || out.size() + count > expected_)
            return false;
        out.insert(out.end(), data_ + pos_, data_ + pos_ + count);
        pos_ += count;
        return true;
    }

    bool Copy(std::vector<uint8_t>& out, size_t distance, size_t count)
    {
        if (distance == 0 || distance > out.size() || out.size() + count > expected_)
            return false;
        for (size_t i = 0; i < count; ++i)
            out.push_back(out[out.size() - distance]);
        return true;
    }

    bool Extended(size_t base, size_t& result)
    {
        size_t value = base;
        for (;;)
        {
            uint8_t byte = 0;
            if (!Read(byte))
                return false;
            if (byte != 0)
            {
                result = value + byte;
                return true;
            }
            value += 255;
        }
    }

    const uint8_t* data_;
    size_t size_;
    size_t expected_;
    size_t pos_ = 0;
    uint8_t first_ = 0;
};

// ---------------------------------------------------------------------------
// Westwood LCW format 80 (OverlayPack / OverlayDataPack), one 8192-byte block.
// Port of MapGenerator\Tools\CheckTerrain.py:lcw.
// ---------------------------------------------------------------------------
bool DecodeLcw80Block(const uint8_t* data, size_t size, std::vector<uint8_t>& out)
{
    out.clear();
    size_t pos = 0;
    auto word = [&](uint16_t& value) -> bool {
        if (pos + 2 > size)
            return false;
        value = static_cast<uint16_t>(data[pos] | (data[pos + 1] << 8));
        pos += 2;
        return true;
    };
    auto copy = [&](size_t offset, size_t count) -> bool {
        if (offset >= out.size())
            return false;
        for (size_t i = 0; i < count; ++i)
            out.push_back(out[offset + i]);
        return true;
    };
    while (pos < size)
    {
        const uint8_t code = data[pos++];
        if (code == 128)
            return true;
        if (code < 128)
        {
            if (pos >= size)
                return false;
            const size_t offset = out.size() - (((static_cast<size_t>(code) & 15) << 8) + data[pos]);
            ++pos;
            if (!copy(offset, (code >> 4) + 3))
                return false;
        }
        else if (code < 192)
        {
            const size_t count = code & 63;
            if (pos + count > size)
                return false;
            out.insert(out.end(), data + pos, data + pos + count);
            pos += count;
        }
        else if (code == 254)
        {
            uint16_t count = 0;
            if (!word(count) || pos >= size)
                return false;
            out.insert(out.end(), count, data[pos]);
            ++pos;
        }
        else
        {
            uint16_t count = 0;
            if (code == 255)
            {
                if (!word(count))
                    return false;
            }
            else
            {
                count = static_cast<uint16_t>((code & 63) + 3);
            }
            uint16_t offset = 0;
            if (!word(offset))
                return false;
            if (!copy(offset, count))
                return false;
        }
        if (out.size() > 8192)
            return false;
    }
    return false;
}

// A 512x512 packed plane: [u16 compressedLen][u16 unpackedLen] blocks.
bool DecodeOverlayPlane(const std::vector<uint8_t>& packed, std::vector<uint8_t>& out)
{
    out.clear();
    size_t pos = 0;
    while (pos < packed.size())
    {
        if (pos + 4 > packed.size())
            return false;
        const uint16_t compressed = static_cast<uint16_t>(packed[pos] | (packed[pos + 1] << 8));
        const uint16_t expected = static_cast<uint16_t>(packed[pos + 2] | (packed[pos + 3] << 8));
        pos += 4;
        if (compressed == 0 || pos + compressed > packed.size())
            return false;
        std::vector<uint8_t> block;
        if (!DecodeLcw80Block(packed.data() + pos, compressed, block))
            return false;
        if (block.size() != expected)
            return false;
        out.insert(out.end(), block.begin(), block.end());
        pos += compressed;
    }
    return out.size() == 512u * 512u;
}

// ---------------------------------------------------------------------------
// INI value helpers
// ---------------------------------------------------------------------------
std::vector<std::string> SplitFields(std::string_view line)
{
    std::vector<std::string> fields;
    size_t start = 0;
    for (;;)
    {
        const size_t comma = line.find(',', start);
        if (comma == std::string_view::npos)
        {
            fields.emplace_back(line.substr(start));
            break;
        }
        fields.emplace_back(line.substr(start, comma - start));
        start = comma + 1;
    }
    for (std::string& field : fields)
    {
        while (!field.empty() && (field.front() == ' ' || field.front() == '\t'))
            field.erase(field.begin());
        while (!field.empty() && (field.back() == ' ' || field.back() == '\t'))
            field.pop_back();
    }
    return fields;
}

int FieldInt(const std::vector<std::string>& fields, size_t index, int fallback = 0)
{
    if (index >= fields.size() || fields[index].empty())
        return fallback;
    return std::atoi(fields[index].c_str());
}

void ParseIntList(std::string_view text, int* values, int count)
{
    size_t start = 0;
    for (int i = 0; i < count; ++i)
    {
        const size_t comma = text.find(',', start);
        const std::string_view part = comma == std::string_view::npos ? text.substr(start) : text.substr(start, comma - start);
        values[i] = std::atoi(std::string(part).c_str());
        if (comma == std::string_view::npos)
            break;
        start = comma + 1;
    }
}

// ---------------------------------------------------------------------------
// House colours: Miscs::GetColorRef (FA2sp\Miscs\Hooks.BugFixes.cpp:33)
//   owner -> rules/map [<owner>] Color=<name> -> [Colors] <name>=H,S,V -> RGB
// ---------------------------------------------------------------------------
struct Hsv
{
    uint8_t H = 0, S = 0, V = 0;
};

// HSVClass::operator RGBClass (FA2pp\FunctionInit.cpp:44)
void HsvToRgb(const Hsv& hsv, uint8_t& r, uint8_t& g, uint8_t& b)
{
    if (hsv.S == 0)
    {
        r = g = b = hsv.V;
        return;
    }
    const uint8_t region = static_cast<uint8_t>(hsv.H / 43);
    const uint8_t remainder = static_cast<uint8_t>((hsv.H - region * 43) * 6);
    const uint8_t p = static_cast<uint8_t>((hsv.V * (255 - hsv.S)) >> 8);
    const uint8_t q = static_cast<uint8_t>((hsv.V * (255 - ((hsv.S * remainder) >> 8))) >> 8);
    const uint8_t t = static_cast<uint8_t>((hsv.V * (255 - ((hsv.S * (255 - remainder)) >> 8))) >> 8);
    switch (region)
    {
    case 0: r = hsv.V; g = t; b = p; break;
    case 1: r = q; g = hsv.V; b = p; break;
    case 2: r = p; g = hsv.V; b = t; break;
    case 3: r = p; g = q; b = hsv.V; break;
    case 4: r = t; g = p; b = hsv.V; break;
    default: r = hsv.V; g = p; b = q; break;
    }
}

class HouseColors
{
public:
    void Build(const IniFile* rules, const IniFile* fadata)
    {
        colors_.clear();
        AddSection(rules);
        AddSection(fadata);   // FAData wins, like FA2sp's second loop
        rules_ = rules;
    }

    // COLORREF (0x00BBGGRR) or 0 when the colour cannot be resolved.
    int Resolve(const IniFile& map, const std::string& owner) const
    {
        std::string colorName;
        // MultimapHelper::TryGetString walks the multimap in REVERSE, so the map
        // document (added last in Variables::RulesMap) overrides rulesmd.ini.
        const IniFile* sources[2] = { &map, rules_ };
        for (const IniFile* source : sources)
        {
            if (!source)
                continue;
            const std::string* value = source->Get(owner, "Color");
            if (value && !value->empty())
            {
                colorName = *value;
                break;
            }
        }
        if (colorName.empty())
            return 0;
        const auto it = colors_.find(IniFile::Upper(colorName));
        return it == colors_.end() ? 0 : it->second;
    }

private:
    void AddSection(const IniFile* ini)
    {
        if (!ini)
            return;
        const auto* entries = ini->Entries("Colors");
        if (!entries)
            return;
        for (const auto& entry : *entries)
        {
            const std::string& value = entry.second;
            Hsv hsv;
            unsigned int h = 0, s = 0, v = 0;
            // sscanf "%hhu,%hhu,%hhu": the doubled entries carry a ';' comment
            // after the first triple, which stops the scan.
            if (sscanf_s(value.c_str(), "%u,%u,%u", &h, &s, &v) != 3)
                continue;
            hsv.H = static_cast<uint8_t>(h);
            hsv.S = static_cast<uint8_t>(s);
            hsv.V = static_cast<uint8_t>(v);
            uint8_t r = 0, g = 0, b = 0;
            HsvToRgb(hsv, r, g, b);
            colors_[IniFile::Upper(entry.first)] = static_cast<int>(RGB(r, g, b));
        }
    }

    std::unordered_map<std::string, int> colors_;
    const IniFile* rules_ = nullptr;
};

// ---------------------------------------------------------------------------
// Tile table (CLoading::InitTMPs + LoadTile)
// ---------------------------------------------------------------------------
struct TileSetInfo
{
    std::string fileName;
    std::string paletteName;
    int tilesInSet = 0;
    int nonMarbleMadness = 0;
    bool allowTiberium = false;
    bool allowToPlace = true;
    bool morphable = false;
    int marbleSet = 0;
};

std::string Format(const char* format, int value)
{
    char buffer[64];
    sprintf_s(buffer, format, value);
    return buffer;
}

bool IsTrueValue(const std::string& value)
{
    return IniFile::Upper(value) == "TRUE";
}

// Loads "{base}{NN}{ext}" with the Westwood fallbacks.  `resolved` receives the
// name that actually loaded; `letter` is the theatre file letter.
bool LoadTileFile(AssetLayer& assets, const std::string& base, char theaterLetter, bool newUrban,
                  std::vector<TileBlock>& blocks, int* blocksX, int* blocksY, std::string& resolved)
{
    const std::string extension = TheaterFileExtension(theaterLetter);
    std::string error;
    std::string candidate = base + extension;
    if (assets.LoadTmp(candidate, blocks, blocksX, blocksY, &error))
    {
        resolved = candidate;
        return true;
    }
    if (newUrban)
    {
        candidate = base + ".urb";
        if (assets.LoadTmp(candidate, blocks, blocksX, blocksY, &error))
        {
            resolved = candidate;
            return true;
        }
    }
    candidate = base + ".tem";
    if (assets.LoadTmp(candidate, blocks, blocksX, blocksY, &error))
    {
        resolved = candidate;
        return true;
    }
    return false;
}

// Inserts `letter` before the extension: "clear01.urb" -> "clear01a.urb".
std::string AlternateName(const std::string& name, char letter)
{
    const size_t dot = name.find_last_of('.');
    if (dot == std::string::npos)
        return name + letter;
    return name.substr(0, dot) + letter + name.substr(dot);
}

}   // namespace

// ---------------------------------------------------------------------------
// Lighting variant selection (the renderer dialog's 31001/31002/31003 sets).
// ---------------------------------------------------------------------------
Lighting PickLighting(const Lighting& source, RendererLighting which)
{
    Lighting result = source;
    result.enabled = which != RendererLighting::None && which != RendererLighting::Current;
    switch (which)
    {
    case RendererLighting::LightningStorm:
        result.red = source.ionRed;
        result.green = source.ionGreen;
        result.blue = source.ionBlue;
        result.ambient = source.ionAmbient;
        result.ground = source.ionGround;
        result.level = source.ionLevel;
        break;
    case RendererLighting::Dominator:
        result.red = source.dominatorRed;
        result.green = source.dominatorGreen;
        result.blue = source.dominatorBlue;
        result.ambient = source.dominatorAmbient;
        result.ground = source.dominatorGround;
        result.level = source.dominatorLevel;
        break;
    default:
        break;
    }
    return result;
}

// ---------------------------------------------------------------------------
// LoadMapScene
// ---------------------------------------------------------------------------
bool LoadMapScene(const RenderOptions& options, MapScene& scene, std::string* error)
{
    auto fail = [error](const char* message) {
        if (error)
            *error = message;
        return false;
    };

    AssetLayer& assets = AssetLayer::Get();
    std::string configureError;
    // The generator keeps its own copies of the rules/theatre INIs and the loose
    // TMP art; those folders are consulted before the game stack when given.
    if (!assets.Configure(options.exeDir, options.gameRoot, &configureError, WidenPath(options.iniDir),
                          WidenPath(options.tileArtDir)))
    {
        if (error)
            *error = "asset layer: " + configureError;
        return false;
    }

    // ---- 1. the map text ------------------------------------------------
    std::vector<uint8_t> mapBytes;
    if (!options.mapPath.empty() && !ReadWholeFileAt(options.mapPath, mapBytes))
    {
        // A map name that resolves through the asset layer (HighPriority, game
        // root, then the MIX stack) still works after the loose-file attempt.
        const wchar_t* slash = wcsrchr(options.mapPath.c_str(), L'\\');
        std::string name;
        for (const wchar_t* p = slash ? slash + 1 : options.mapPath.c_str(); *p; ++p)
            name.push_back(*p < 128 ? static_cast<char>(*p) : '?');
        if (!assets.ReadFile(name, mapBytes))
            return fail("map file not found (neither loose nor through the asset stack)");
    }
    if (mapBytes.empty())
        return fail("map file is empty");
    const std::string mapText(mapBytes.begin(), mapBytes.end());

    IniFile mapIni;
    mapIni.Parse(mapText);

    // ---- 2. [Map] -------------------------------------------------------
    int size[4] = { 0, 0, 0, 0 };
    ParseIntList(mapIni.String("Map", "Size"), size, 4);
    scene.map.width = size[2];
    scene.map.height = size[3];
    if (scene.map.width <= 0 || scene.map.height <= 0 || scene.map.width > 256 || scene.map.height > 256)
        return fail("[Map] Size is missing or out of range");
    int localSize[4] = { 0, 0, 0, 0 };
    if (!mapIni.String("Map", "LocalSize").empty())
    {
        ParseIntList(mapIni.String("Map", "LocalSize"), localSize, 4);
        scene.map.localLeft = localSize[0];
        scene.map.localTop = localSize[1];
        scene.map.localWidth = localSize[2];
        scene.map.localHeight = localSize[3];
    }
    else
    {
        scene.map.localWidth = scene.map.width;
        scene.map.localHeight = scene.map.height;
    }
    scene.map.theater = mapIni.String("Map", "Theater", "TEMPERATE");
    scene.map.wph = scene.map.width + scene.map.height;
    scene.map.cells.assign(static_cast<size_t>(scene.map.wph) * static_cast<size_t>(scene.map.wph), Cell{});

    char theaterLetter = TheaterSuffixLetter(scene.map.theater);

    // ---- 3. [IsoMapPack5] ----------------------------------------------
    {
        std::vector<uint8_t> packed;
        if (!ReadPackedSection(mapIni, "IsoMapPack5", packed))
            return fail("[IsoMapPack5] is missing or not base64");
        std::vector<uint8_t> unpacked;
        size_t pos = 0;
        const size_t limit = static_cast<size_t>(scene.map.wph + 1) * static_cast<size_t>(scene.map.wph + 1) * 11;
        while (pos < packed.size())
        {
            if (pos + 4 > packed.size())
                return fail("truncated IsoMapPack5 segment header");
            const uint16_t compressed = static_cast<uint16_t>(packed[pos] | (packed[pos + 1] << 8));
            const uint16_t expected = static_cast<uint16_t>(packed[pos + 2] | (packed[pos + 3] << 8));
            pos += 4;
            if (compressed == 0 || pos + compressed > packed.size() || unpacked.size() + expected > limit)
                return fail("invalid IsoMapPack5 segment");
            LzoReader reader(packed.data() + pos, compressed, expected);
            std::vector<uint8_t> block;
            if (!reader.Run(block) || block.size() != expected)
                return fail("IsoMapPack5 LZO block did not decode");
            unpacked.insert(unpacked.end(), block.begin(), block.end());
            pos += compressed;
        }
        if (unpacked.size() % 11 != 0)
            return fail("incomplete IsoMapPack5 record");

        int records = 0;
        int minSum = 0, maxSum = 0, minDiff = 0, maxDiff = 0;
        int subMax = 0, levelMax = 0, outside = 0, duplicates = 0;
        for (size_t offset = 0; offset + 11 <= unpacked.size(); offset += 11)
        {
            const uint8_t* record = unpacked.data() + offset;
            const int16_t fileX = static_cast<int16_t>(record[0] | (record[1] << 8));
            const int16_t fileY = static_cast<int16_t>(record[2] | (record[3] << 8));
            const uint32_t tile = static_cast<uint32_t>(record[4]) | (static_cast<uint32_t>(record[5]) << 8) |
                                  (static_cast<uint32_t>(record[6]) << 16) | (static_cast<uint32_t>(record[7]) << 24);
            const uint8_t subTile = record[8];
            const uint8_t level = record[9];
            const uint8_t ice = record[10];
            ++records;
            const int sum = fileX + fileY;
            const int diff = fileX - fileY;
            if (records == 1)
            {
                minSum = maxSum = sum;
                minDiff = maxDiff = diff;
            }
            else
            {
                minSum = std::min(minSum, sum);
                maxSum = std::max(maxSum, sum);
                minDiff = std::min(minDiff, diff);
                maxDiff = std::max(maxDiff, diff);
            }
            subMax = std::max<int>(subMax, subTile);
            levelMax = std::max<int>(levelMax, level);
            if (fileX <= 0 || fileY <= 0)
            {
                ++outside;
                continue;
            }
            // File (fx, fy) -> editor (eY, eX).
            Cell* cell = scene.map.At(fileY, fileX);
            if (!cell)
            {
                ++outside;
                continue;
            }
            if (cell->tileIndex != 0 || cell->tileIndexHiPart != 0 || cell->height != 0)
                ++duplicates;
            cell->tileIndex = static_cast<uint16_t>(tile & 0xFFFF);
            cell->tileIndexHiPart = static_cast<uint16_t>(tile >> 16);
            cell->tileSubIndex = subTile;
            cell->height = level;
            cell->iceGrowth = ice;
        }
        // Plane checksum so the Python cross-check can compare every cell, not
        // just the record count (FNV-1a over tileIndex/subTile/height).
        uint32_t cellHash = 2166136261u;
        for (const Cell& cell : scene.map.cells)
        {
            const uint8_t bytes[6] = { static_cast<uint8_t>(cell.tileIndex), static_cast<uint8_t>(cell.tileIndex >> 8),
                                       static_cast<uint8_t>(cell.tileIndexHiPart), cell.tileSubIndex, cell.height,
                                       static_cast<uint8_t>(cell.tileIndexHiPart >> 8) };
            for (uint8_t byte : bytes)
            {
                cellHash ^= byte;
                cellHash *= 16777619u;
            }
        }
        Log("[map] IsoMapPack5: %d records, fx+fy in [%d,%d], fx-fy in [%d,%d], subTile max %d, level max %d, "
            "outside %d, duplicate cells %d, cell hash 0x%08X",
            records, minSum, maxSum, minDiff, maxDiff, subMax, levelMax, outside, duplicates, cellHash);
    }

    // ---- 4. [OverlayPack] / [OverlayDataPack] ---------------------------
    {
        std::vector<uint8_t> packedTypes;
        std::vector<uint8_t> packedData;
        std::vector<uint8_t> overlay;
        std::vector<uint8_t> overlayData;
        const bool hasTypes = ReadPackedSection(mapIni, "OverlayPack", packedTypes) &&
                              DecodeOverlayPlane(packedTypes, overlay);
        const bool hasData = ReadPackedSection(mapIni, "OverlayDataPack", packedData) &&
                             DecodeOverlayPlane(packedData, overlayData);
        int count = 0;
        int histogram[4] = { 0, 0, 0, 0 };
        for (int fileX = 0; fileX < 512; ++fileX)
        {
            for (int fileY = 0; fileY < 512; ++fileY)
            {
                const size_t fileIndex = static_cast<size_t>(fileX) + 512u * static_cast<size_t>(fileY);
                const uint8_t type = hasTypes ? overlay[fileIndex] : 0xFF;
                if (type == 0xFF)
                    continue;
                Cell* cell = scene.map.At(fileY, fileX);
                if (!cell)
                    continue;
                cell->overlay = type;
                cell->overlayData = hasData ? overlayData[fileIndex] : 0;
                ++count;
                histogram[type >> 6]++;
            }
        }
        uint32_t overlayHash = 2166136261u;
        for (const Cell& cell : scene.map.cells)
        {
            overlayHash ^= cell.overlay;
            overlayHash *= 16777619u;
            overlayHash ^= cell.overlayData;
            overlayHash *= 16777619u;
        }
        Log("[map] overlay cells: %d (types by high bits: %d/%d/%d/%d), plane size %u/%u, overlay hash 0x%08X", count,
            histogram[0], histogram[1], histogram[2], histogram[3], static_cast<unsigned>(overlay.size()),
            static_cast<unsigned>(overlayData.size()), overlayHash);
    }

    // ---- 5. [Lighting] --------------------------------------------------
    {
        Lighting& light = scene.map.lighting;
        light.red = static_cast<float>(mapIni.Double("Lighting", "Red", 1.0));
        light.green = static_cast<float>(mapIni.Double("Lighting", "Green", 1.0));
        light.blue = static_cast<float>(mapIni.Double("Lighting", "Blue", 0.5));
        light.ambient = static_cast<float>(mapIni.Double("Lighting", "Ambient", 1.0));
        light.ground = static_cast<float>(mapIni.Double("Lighting", "Ground", 0.008));
        light.level = static_cast<float>(mapIni.Double("Lighting", "Level", 0.087));
        light.ionRed = static_cast<float>(mapIni.Double("Lighting", "IonRed", 1.0));
        light.ionGreen = static_cast<float>(mapIni.Double("Lighting", "IonGreen", 1.0));
        light.ionBlue = static_cast<float>(mapIni.Double("Lighting", "IonBlue", 0.5));
        light.ionAmbient = static_cast<float>(mapIni.Double("Lighting", "IonAmbient", 1.0));
        light.ionGround = static_cast<float>(mapIni.Double("Lighting", "IonGround", 0.008));
        light.ionLevel = static_cast<float>(mapIni.Double("Lighting", "IonLevel", 0.087));
        light.dominatorRed = static_cast<float>(mapIni.Double("Lighting", "DominatorRed", 1.0));
        light.dominatorGreen = static_cast<float>(mapIni.Double("Lighting", "DominatorGreen", 1.0));
        light.dominatorBlue = static_cast<float>(mapIni.Double("Lighting", "DominatorBlue", 0.5));
        light.dominatorAmbient = static_cast<float>(mapIni.Double("Lighting", "DominatorAmbient", 1.0));
        light.dominatorGround = static_cast<float>(mapIni.Double("Lighting", "DominatorGround", 0.008));
        light.dominatorLevel = static_cast<float>(mapIni.Double("Lighting", "DominatorLevel", 0.087));
        light.enabled = options.lighting != RendererLighting::None && options.lighting != RendererLighting::Current;
        Log("[map] lighting Normal R/G/B=%.4f/%.4f/%.4f Ambient=%.4f Ground=%.4f Level=%.4f (enabled=%d)",
            light.red, light.green, light.blue, light.ambient, light.ground, light.level, light.enabled ? 1 : 0);
    }

    // ---- 6. rulesmd.ini / artmd.ini -------------------------------------
    // The art database is keyed by the *rules* Image value, never by the type
    // id: CLoadingExt::GetArtID is rules[ID].Image ?: ID, and every art lookup
    // (Sequence/Guard/Shadow/Remapable/Palette/...) uses that id.  Image= on an
    // art section only names the SHP/VXL stem (GetBuildingFileID).
    IniFile rulesIni;
    if (assets.ReadIni("rulesmd.ini", scene.rulesIni, true))
        rulesIni.Parse(scene.rulesIni);
    else
        Log("[map] rulesmd.ini not found");
    if (!assets.ReadIni("artmd.ini", scene.artIni, true))
    {
        scene.artIni.clear();
        Log("[map] artmd.ini not found");
    }
    // The size here is the normalised merge the object code parses, which is
    // not the file size (comments and blank lines are dropped).
    Log("[assets] rules %s -> normalised %u bytes", assets.Locate("rulesmd.ini").source.c_str(),
        static_cast<unsigned>(scene.rulesIni.size()));
    Log("[assets] art %s -> normalised %u bytes", assets.Locate("artmd.ini").source.c_str(),
        static_cast<unsigned>(scene.artIni.size()));

    // ---- 7. FAData.ini and the object records ---------------------------
    // FAData.ini holds [ExtConfigs], [Colors] and the voxel-turret tables.
    // FA2sp owns exactly one copy next to FinalAlert2YR.dat, but this tree has
    // several, so the search order is fixed and every hit is logged with its
    // path and size (a wrong FAData silently changes every file-name lookup).
    IniFile fadata;
    {
        std::wstring fadataPath;
        std::string fadataText;
        std::vector<uint8_t> raw;
        const std::wstring candidates[] = {
            WidenPath(options.fa2Data),
            assets.GameRoot() + L"\\FAData.ini",
            options.exeDir + L"\\FAData.ini",
            options.exeDir + L"\\..\\..\\Supplementary\\FAData.ini",
            assets.AssetRoot() + L"\\..\\Supplementary\\FAData.ini",
            assets.AssetRoot() + L"\\FAData.ini",
        };
        for (const std::wstring& candidate : candidates)
        {
            if (candidate.empty())
                continue;
            if (ReadWholeFileAt(candidate, raw) && !raw.empty())
            {
                fadataPath = candidate;
                fadataText.assign(raw.begin(), raw.end());
                break;
            }
        }
        if (!fadataPath.empty())
        {
            fadata.Parse(fadataText);
            ExtConfigs::Load(fadata);
            Log("[assets] fadata %s (%u bytes)", NarrowPath(fadataPath).c_str(),
                static_cast<unsigned>(raw.size()));
            Log("[assets] extconfigs OverlayDataLimit=%d UseStrictNewTheater=%d NewTheaterType=%d",
                ExtConfigs::OverlayDataLimit, ExtConfigs::UseStrictNewTheater ? 1 : 0,
                ExtConfigs::NewTheaterType ? 1 : 0);
            Log("[assets] extconfigs ArtImageSwap=%d InGameDisplay.Shadow=%d HideNoRubbleBuilding=%d ExtFacings=%d",
                ExtConfigs::ArtImageSwap ? 1 : 0, ExtConfigs::InGameDisplay_Shadow ? 1 : 0,
                ExtConfigs::HideNoRubbleBuilding ? 1 : 0, ExtConfigs::ExtFacings ? 1 : 0);
        }
        else
        {
            Log("[assets] fadata not found (searched 6 locations); ExtConfigs defaults in use");
        }
    }

    HouseColors colors;
    colors.Build(&rulesIni, &fadata);

    auto stampCell = [&scene](int x, int y, Cell*& cell) -> bool {
        cell = scene.map.At(x, y);
        return cell != nullptr;
    };

    if (const auto* entries = mapIni.Entries("Structures"))
    {
        for (const auto& entry : *entries)
        {
            const std::vector<std::string> fields = SplitFields(entry.second);
            if (fields.size() < 5)
                continue;
            BuildingRecord record;
            record.typeId = fields[1];
            record.strength = FieldInt(fields, 2, 256);
            record.y = FieldInt(fields, 3);
            record.x = FieldInt(fields, 4);
            record.facing = FieldInt(fields, 5);
            record.poweredOn = fields.size() > 9 ? fields[9] != "0" : true;
            record.powerUpCount = FieldInt(fields, 10, 0);
            record.powerUps[0] = fields.size() > 12 ? FieldInt(fields, 12, -1) : -1;
            record.powerUps[1] = fields.size() > 13 ? FieldInt(fields, 13, -1) : -1;
            record.powerUps[2] = fields.size() > 14 ? FieldInt(fields, 14, -1) : -1;
            record.house = colors.Resolve(mapIni, fields[0]);
            const int index = static_cast<int>(scene.map.buildings.size());
            scene.map.buildings.push_back(record);
            Cell* cell = nullptr;
            if (stampCell(record.x, record.y, cell))
                cell->structure = static_cast<int16_t>(index);
        }
    }
    if (const auto* entries = mapIni.Entries("Units"))
    {
        for (const auto& entry : *entries)
        {
            const std::vector<std::string> fields = SplitFields(entry.second);
            if (fields.size() < 5)
                continue;
            UnitRecord record;
            record.typeId = fields[1];
            record.health = FieldInt(fields, 2, 256);
            record.y = FieldInt(fields, 3);
            record.x = FieldInt(fields, 4);
            record.facing = FieldInt(fields, 5);
            record.status = fields.size() > 6 ? fields[6] : std::string();
            record.veterancy = FieldInt(fields, 8, 0);
            record.isAboveGround = fields.size() > 10 ? fields[10] : std::string("0");
            record.house = colors.Resolve(mapIni, fields[0]);
            const int index = static_cast<int>(scene.map.units.size());
            scene.map.units.push_back(record);
            Cell* cell = nullptr;
            if (stampCell(record.x, record.y, cell))
                cell->unit = static_cast<int16_t>(index);
        }
    }
    if (const auto* entries = mapIni.Entries("Aircraft"))
    {
        for (const auto& entry : *entries)
        {
            const std::vector<std::string> fields = SplitFields(entry.second);
            if (fields.size() < 5)
                continue;
            UnitRecord record;
            record.typeId = fields[1];
            record.health = FieldInt(fields, 2, 256);
            record.y = FieldInt(fields, 3);
            record.x = FieldInt(fields, 4);
            record.facing = FieldInt(fields, 5);
            record.status = fields.size() > 6 ? fields[6] : std::string();
            record.veterancy = FieldInt(fields, 8, 0);
            record.isAboveGround = std::string();
            record.house = colors.Resolve(mapIni, fields[0]);
            const int index = static_cast<int>(scene.map.aircraft.size());
            scene.map.aircraft.push_back(record);
            Cell* cell = nullptr;
            if (stampCell(record.x, record.y, cell))
                cell->aircraft = static_cast<int16_t>(index);
        }
    }
    if (const auto* entries = mapIni.Entries("Infantry"))
    {
        for (const auto& entry : *entries)
        {
            const std::vector<std::string> fields = SplitFields(entry.second);
            if (fields.size() < 5)
                continue;
            InfantryRecord record;
            record.typeId = fields[1];
            record.health = FieldInt(fields, 2, 256);
            record.y = FieldInt(fields, 3);
            record.x = FieldInt(fields, 4);
            record.subCell = FieldInt(fields, 5, 0);
            record.status = fields.size() > 6 ? fields[6] : std::string();
            record.facing = FieldInt(fields, 7, 0);
            record.veterancy = FieldInt(fields, 9, 0);
            record.isAboveGround = fields.size() > 11 ? fields[11] : std::string("0");
            record.house = colors.Resolve(mapIni, fields[0]);
            const int index = static_cast<int>(scene.map.infantry.size());
            scene.map.infantry.push_back(record);
            Cell* cell = nullptr;
            if (stampCell(record.x, record.y, cell))
            {
                const int subCell = record.subCell >= 0 && record.subCell < 3 ? record.subCell : 0;
                if (cell->infantry[subCell] < 0)
                    cell->infantry[subCell] = static_cast<int16_t>(index);
                else
                {
                    for (int i = 0; i < 3; ++i)
                    {
                        if (cell->infantry[i] < 0)
                        {
                            cell->infantry[i] = static_cast<int16_t>(index);
                            break;
                        }
                    }
                }
            }
        }
    }
    if (const auto* entries = mapIni.Entries("Terrain"))
    {
        for (const auto& entry : *entries)
        {
            const int packed = std::atoi(entry.first.c_str());
            TerrainRecord record;
            record.typeId = entry.second;
            // [Terrain] keys are the packed cell number: eY + 1000 * eX.
            record.x = packed / 1000;
            record.y = packed % 1000;
            const int index = static_cast<int>(scene.map.terrains.size());
            scene.map.terrains.push_back(record);
            Cell* cell = nullptr;
            if (stampCell(record.x, record.y, cell))
                cell->terrain = static_cast<int16_t>(index);
        }
    }
    if (const auto* entries = mapIni.Entries("Smudge"))
    {
        for (const auto& entry : *entries)
        {
            const std::vector<std::string> fields = SplitFields(entry.second);
            if (fields.size() < 3)
                continue;
            SmudgeRecord record;
            record.typeId = fields[0];
            record.x = FieldInt(fields, 1);
            record.y = FieldInt(fields, 2);
            const int index = static_cast<int>(scene.map.smudges.size());
            scene.map.smudges.push_back(record);
            Cell* cell = nullptr;
            if (stampCell(record.x, record.y, cell))
                cell->smudge = static_cast<int16_t>(index);
        }
    }

    Log("[map] %dx%d wph=%d local=%d,%d,%d,%d theater=%s", scene.map.width, scene.map.height, scene.map.wph,
        scene.map.localLeft, scene.map.localTop, scene.map.localWidth, scene.map.localHeight,
        scene.map.theater.c_str());
    Log("[map] objects: structures=%u units=%u aircraft=%u infantry=%u terrain=%u smudge=%u",
        static_cast<unsigned>(scene.map.buildings.size()), static_cast<unsigned>(scene.map.units.size()),
        static_cast<unsigned>(scene.map.aircraft.size()), static_cast<unsigned>(scene.map.infantry.size()),
        static_cast<unsigned>(scene.map.terrains.size()), static_cast<unsigned>(scene.map.smudges.size()));
    for (const auto& building : scene.map.buildings)
        Log("[obj] structure %-12s cell=(%d,%d) facing=%d strength=%d house=0x%06X", building.typeId.c_str(),
            building.x, building.y, building.facing, building.strength, static_cast<unsigned>(building.house));

    // ---- 8. [AudioVisual] rules ----------------------------------------
    // MultimapHelper::GetSingle (FA2sp\Helpers\MultimapHelper.cpp:77): parse a
    // float and scale by 0.01 when the text carries a '%'.  Stock rules ship
    // ConditionYellow=50% / ConditionRed=25%, so the raw atof value would be
    // 50x too large and mark every object as damaged.
    auto rulesSingle = [&rulesIni](const char* key, float fallback) {
        const std::string text = rulesIni.String("AudioVisual", key);
        if (text.empty())
            return fallback;
        float value = 0.0f;
        if (sscanf_s(text.c_str(), "%f", &value) != 1)
            return fallback;
        if (text.find('%') != std::string::npos)
            value *= 0.01f;
        return value;
    };
    scene.rules.conditionYellow = rulesSingle("ConditionYellow", 0.5f);
    scene.rules.conditionRed = rulesSingle("ConditionRed", 0.25f);
    scene.rules.extraUnitLight = rulesSingle("ExtraUnitLight", 0.2f);
    scene.rules.extraInfantryLight = rulesSingle("ExtraInfantryLight", 0.2f);
    scene.rules.extraAircraftLight = rulesSingle("ExtraAircraftLight", 0.2f);
    Log("[map] rules: conditionYellow=%.3f conditionRed=%.3f extraUnit=%.3f extraInfantry=%.3f extraAircraft=%.3f",
        scene.rules.conditionYellow, scene.rules.conditionRed, scene.rules.extraUnitLight,
        scene.rules.extraInfantryLight, scene.rules.extraAircraftLight);

    // ---- 9. the theatre tile table -------------------------------------
    {
        std::string theaterName = scene.map.theater;
        for (char& c : theaterName)
            c = static_cast<char>(::tolower(static_cast<unsigned char>(c)));

        // The theatre INI stem is NOT the full theatre name: the game ships
        // temperat(md).ini and urbann(md).ini, not temperatemd.ini.  Map the
        // name to the stem first and keep the unmapped spelling as a fallback
        // so modded theatres that really do ship "<theater>md.ini" still work.
        std::string stem = theaterName;
        const std::string upperTheater = IniFile::Upper(scene.map.theater);
        if (upperTheater == "TEMPERATE")
            stem = "temperat";
        else if (upperTheater == "SNOW")
            stem = "snow";
        else if (upperTheater == "URBAN")
            stem = "urban";
        else if (upperTheater == "NEWURBAN")
            stem = "urbann";
        else if (upperTheater == "DESERT")
            stem = "desert";
        else if (upperTheater == "LUNAR")
            stem = "lunar";

        const std::string candidates[4] = { stem + "md.ini", stem + ".ini", theaterName + "md.ini",
                                            theaterName + ".ini" };
        std::string iniName;
        std::string theaterText;
        std::string tried[4];
        int triedCount = 0;
        for (const std::string& candidate : candidates)
        {
            bool alreadyTried = false;
            for (int i = 0; i < triedCount; ++i)
                if (tried[i] == candidate)
                    alreadyTried = true;
            if (alreadyTried)
                continue;
            tried[triedCount++] = candidate;
            if (assets.ReadIni(candidate, theaterText, true) && !theaterText.empty())
            {
                iniName = candidate;
                break;
            }
            theaterText.clear();
        }
        if (iniName.empty())
            return fail(("theatre INI not found: " + stem + "md.ini").c_str());

        IniFile theater;
        theater.Parse(theaterText);

        const bool newUrban = IniFile::Upper(scene.map.theater) == "NEWURBAN";
        const char* extension = TheaterFileExtension(theaterLetter);
        const std::string isoPalette = FullPaletteName("iso", theaterLetter);
        Palette* isoPal = const_cast<Palette*>(assets.LoadPalette(isoPalette));
        if (!isoPal)
            Log("[tiles] ISO palette %s missing", isoPalette.c_str());

        const int waterSet = theater.Int("General", "WaterSet", -1);

        // Pass 1: count, flags, starts; pass 2: load the tiles; pass 3:
        // MarbleMadness.  CLoading::InitTMPs does the same three walks.
        std::vector<std::string> resolvedTiles;
        std::vector<std::string> missingTiles;
        std::vector<TileSetInfo> sets;
        for (int i = 0; i < 10000; ++i)
        {
            const std::string section = Format("TileSet%04d", i);
            if (!theater.HasSection(section))
                break;
            TileSetInfo info;
            info.fileName = theater.String(section, "FileName");
            info.tilesInSet = theater.Int(section, "TilesInSet", 0);
            info.allowTiberium = IsTrueValue(theater.String(section, "AllowTiberium"));
            info.morphable = IsTrueValue(theater.String(section, "Morphable"));
            info.allowToPlace = IniFile::Upper(theater.String(section, "AllowToPlace")) != "NO";
            info.nonMarbleMadness = theater.Int(section, "NonMarbleMadness", 0);
            info.marbleSet = theater.Int(section, "MarbleMadness", 0);
            const std::string customPalette = theater.String(section, "CustomPalette");
            if (customPalette.empty())
                info.paletteName = isoPalette;
            else
                info.paletteName = FullPaletteName(customPalette, theaterLetter);
            sets.push_back(info);
        }
        if (sets.empty())
            return fail("the theatre INI has no [TileSetNNNN] sections");

        for (size_t setIndex = 0; setIndex < sets.size(); ++setIndex)
        {
            const TileSetInfo& info = sets[static_cast<size_t>(setIndex)];
            scene.tiles.tileSetStarts.push_back(static_cast<int>(scene.tiles.tiles.size()));
            const Palette* palette = assets.LoadPalette(info.paletteName);
            if (!palette)
                palette = isoPal;
            scene.tiles.tileSetPalettes[static_cast<int>(setIndex)] = palette;
            if (!palette)
                Log("[tiles] set %u palette %s missing", static_cast<unsigned>(setIndex), info.paletteName.c_str());

            for (int local = 1; local <= info.tilesInSet; ++local)
            {
                const std::string base = info.fileName + Format("%02d", local);
                std::vector<TileBlock> blocks;
                int blocksX = 0;
                int blocksY = 0;
                std::string resolved;
                TileType type;
                type.tileSet = static_cast<int>(setIndex);
                type.allowTiberium = info.allowTiberium ? 1 : 0;
                type.allowToPlace = info.allowToPlace ? 1 : 0;
                type.morphable = info.morphable ? 1 : 0;
                type.nonMarbleMadness = info.nonMarbleMadness;

                if (LoadTileFile(assets, base, theaterLetter, newUrban, blocks, &blocksX, &blocksY, resolved))
                {
                    type.blocks = std::move(blocks);
                    type.tileBlockCount = static_cast<int>(type.blocks.size());
                    type.width = static_cast<int16_t>(blocksX);
                    type.height = static_cast<int16_t>(blocksY);
                    if (static_cast<int>(setIndex) == waterSet)
                    {
                        for (TileBlock& block : type.blocks)
                            block.terrainTypeAlt = 0x09;
                    }
                    // The a/b/c/d companion TMPs (CLoading::LoadTile's
                    // replacement loop).
                    for (char letter = 'a'; letter <= 'd'; ++letter)
                    {
                        const std::string alternate = AlternateName(resolved, letter);
                        std::vector<TileBlock> altBlocks;
                        int altX = 0;
                        int altY = 0;
                        std::string error2;
                        if (!assets.LoadTmp(alternate, altBlocks, &altX, &altY, &error2))
                            break;
                        auto alt = std::make_shared<TileType>();
                        alt->tileSet = type.tileSet;
                        alt->allowTiberium = type.allowTiberium;
                        alt->allowToPlace = type.allowToPlace;
                        alt->morphable = type.morphable;
                        alt->nonMarbleMadness = type.nonMarbleMadness;
                        alt->blocks = std::move(altBlocks);
                        alt->tileBlockCount = static_cast<int>(alt->blocks.size());
                        alt->width = static_cast<int16_t>(altX);
                        alt->height = static_cast<int16_t>(altY);
                        if (static_cast<int>(setIndex) == waterSet)
                        {
                            for (TileBlock& block : alt->blocks)
                                block.terrainTypeAlt = 0x09;
                        }
                        type.altTypes.push_back(alt);
                    }
                    resolvedTiles.push_back(resolved);
                }
                else
                {
                    missingTiles.push_back(base + extension);
                }
                scene.tiles.tiles.push_back(std::move(type));
            }
        }
        scene.tiles.tileSetStarts.push_back(static_cast<int>(scene.tiles.tiles.size()));

        // Pass 3: MarbleMadness (TILEDATA::wMarbleGround in the editor).
        const int tileCount = static_cast<int>(scene.tiles.tiles.size());
        for (size_t setIndex = 0; setIndex < sets.size(); ++setIndex)
        {
            const int marbleSet = sets[setIndex].marbleSet;
            const int start = scene.tiles.tileSetStarts[setIndex];
            const int end = setIndex + 1 < scene.tiles.tileSetStarts.size()
                                ? scene.tiles.tileSetStarts[setIndex + 1]
                                : tileCount;
            for (int tile = start; tile < end; ++tile)
            {
                if (tile < 0 || tile >= tileCount)
                    continue;
                if (marbleSet > 0 && marbleSet + 1 < static_cast<int>(scene.tiles.tileSetStarts.size()))
                    scene.tiles.tiles[static_cast<size_t>(tile)].frameModeIndex =
                        scene.tiles.tileSetStarts[static_cast<size_t>(marbleSet)] + (tile - start);
                else
                    scene.tiles.tiles[static_cast<size_t>(tile)].frameModeIndex = -1;
            }
        }

        {
            const std::string summary = assets.OverrideSummary();
            if (!summary.empty())
                Log("[assets] overrides: %s", summary.c_str());
        }
        Log("[tiles] ini=%s sets=%u tiles=%d resolved=%u missing=%u", iniName.c_str(),
            static_cast<unsigned>(sets.size()), scene.tiles.TileDataCount(),
            static_cast<unsigned>(resolvedTiles.size()), static_cast<unsigned>(missingTiles.size()));
        for (const std::string& missing : missingTiles)
            Log("[tiles] MISSING %s", missing.c_str());
        if (DebugEnabled())
        {
            std::vector<std::string> names(resolvedTiles);
            names.insert(names.end(), missingTiles.begin(), missingTiles.end());
            assets.DumpDiagnostics(DiagnosticsPath(L"maprender-assets.txt"), names);
        }
    }

    if (scene.tiles.tiles.empty())
        return fail("the theatre tile table is empty");
    return true;
}

}   // namespace mrender
