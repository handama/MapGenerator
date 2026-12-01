// ============================================================================
// MapRenderAssets.cpp - the game asset stack the renderer reads.
//
// Everything here reproduces FA2sp's file lookup:
//   * CLoadingExt::ReadWholeFile (FA2sp\Ext\CLoading\Body.LoadObjects.cpp:5440)
//     - the loose-file order and the basename-only mix lookup;
//   * CLoadingExt::InitMixFilesFix (Body.cpp:74) - the archive load order that
//     Release\FA2sp.log records, including "a name that is not a loose file is
//     searched inside the archives opened so far and opened as a nested mix";
//   * MinInfo::unpack_mix / wwGetID (Body.MixManager.cpp:235-407) - the three
//     MIX header variants, the 80-byte keySource -> 56-byte Blowfish key
//     derivation (40-byte modular exponentiation with e = 0x10001) and the
//     8-byte-block ECB decrypt of the index, ported from
//     MapGenerator\Release\_assetprobe\mixlib.py (which was verified against
//     the real archives).
//   * CLoading::InitTMPs / LoadTile (Release\CNC_TS_and_RA2_Mission_Editor\
//     MissionEditor\Loading.cpp:4373) and MissionEditorPackLib's tmp_ts_draw
//     (tmp_ts_draw, line 1023) for the TS TMP layout.
//   * LoadSHPImage (MissionEditorPackLib.cpp:952) for the SHP frame
//     normalisation.
//
// No zlib / OpenSSL dependency: CRC-32, Blowfish and the RSA transform are
// implemented here (the Blowfish pi tables live in MapRenderBlowfish.h).
// ============================================================================

#include "pch.h"

#include "MapRenderAssets.h"

#include "MapRenderBlowfish.h"

#include <algorithm>
#include <array>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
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
std::string PathToUtf8(std::wstring_view path)
{
    if (path.empty())
        return {};
    const int wideLength = static_cast<int>(path.size());
    const int length = ::WideCharToMultiByte(CP_UTF8, 0, path.data(), wideLength, nullptr, 0, nullptr, nullptr);
    if (length == 0)
        return {};
    std::string text(static_cast<size_t>(length), '\0');
    ::WideCharToMultiByte(CP_UTF8, 0, path.data(), wideLength, text.data(), length, nullptr, nullptr);
    return text;
}

namespace
{
// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
constexpr uint32_t kMixFlagChecksum = 0x00010000u;
constexpr uint32_t kMixFlagEncrypted = 0x00020000u;

// TS TMP: the diamond of one 60x30 block steps by 30 px horizontally and 15 px
// vertically per template column/row.  Verified against the reference render:
// block x = header.x - (col - row) * 30, y = header.y - (col + row) * 15.
constexpr int kTmpStepX = 30;
constexpr int kTmpStepY = 15;

uint16_t U16(const uint8_t* p)
{
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}

uint32_t U32(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

int32_t S32(const uint8_t* p)
{
    return static_cast<int32_t>(U32(p));
}

// Asset names are ASCII; the surrounding paths are not (Chinese install dirs),
// so only the name part goes through here.
std::wstring Widen(const std::string& text)
{
    std::wstring out;
    out.reserve(text.size());
    for (char c : text)
        out.push_back(static_cast<wchar_t>(static_cast<unsigned char>(c)));
    return out;
}

std::string NarrowAscii(const std::wstring& text)
{
    std::string out;
    out.reserve(text.size());
    for (wchar_t c : text)
        out.push_back(c < 128 ? static_cast<char>(c) : '?');
    return out;
}

std::string UpperAscii(std::string_view text)
{
    std::string out(text);
    for (char& c : out)
    {
        if (c >= 'a' && c <= 'z')
            c = static_cast<char>(c - 'a' + 'A');
    }
    return out;
}

bool EndsWithNoCase(const std::string& text, std::string_view suffix)
{
    if (text.size() < suffix.size())
        return false;
    const size_t offset = text.size() - suffix.size();
    for (size_t i = 0; i < suffix.size(); ++i)
    {
        char a = text[offset + i];
        char b = suffix[i];
        if (a >= 'a' && a <= 'z')
            a = static_cast<char>(a - 'a' + 'A');
        if (b >= 'a' && b <= 'z')
            b = static_cast<char>(b - 'a' + 'A');
        if (a != b)
            return false;
    }
    return true;
}

std::string BaseName(std::string_view path)
{
    size_t pos = path.find_last_of("\\/");
    return pos == std::string_view::npos ? std::string(path) : std::string(path.substr(pos + 1));
}

std::wstring TrimTrailingSlash(std::wstring path)
{
    while (!path.empty() && (path.back() == L'\\' || path.back() == L'/'))
        path.pop_back();
    return path;
}

bool DebugEnabled()
{
    static const bool enabled = []() {
        wchar_t buffer[8] = {};
        const DWORD length = ::GetEnvironmentVariableW(L"RMG_RENDER_DEBUG", buffer, 8);
        return length > 0 && buffer[0] == L'1';
    }();
    return enabled;
}

// Appends "<log>" next to the executable (the renderer's shared diagnostic log).
void DebugLog(const char* format, ...)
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

bool FileExists(const std::wstring& path)
{
    const DWORD attributes = ::GetFileAttributesW(path.c_str());
    return attributes != INVALID_FILE_ATTRIBUTES && (attributes & FILE_ATTRIBUTE_DIRECTORY) == 0;
}

bool ReadWholeLooseFile(const std::wstring& path, std::vector<uint8_t>& out)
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

// ANSI text file (FinalAlert.ini is written in the local code page).
bool ReadAnsiTextFile(const std::wstring& path, std::string& out)
{
    std::vector<uint8_t> bytes;
    if (!ReadWholeLooseFile(path, bytes))
        return false;
    out.assign(bytes.begin(), bytes.end());
    return true;
}

std::wstring AnsiToWide(const std::string& text)
{
    if (text.empty())
        return std::wstring();
    const int need = ::MultiByteToWideChar(CP_ACP, 0, text.c_str(), static_cast<int>(text.size()), nullptr, 0);
    if (need <= 0)
        return std::wstring();
    std::wstring out(static_cast<size_t>(need), L'\0');
    ::MultiByteToWideChar(CP_ACP, 0, text.c_str(), static_cast<int>(text.size()), &out[0], need);
    return out;
}

// ---------------------------------------------------------------------------
// CRC-32 with zlib semantics (reflected, poly 0xEDB88320).
// ---------------------------------------------------------------------------
const std::array<uint32_t, 256>& CrcTable()
{
    static const std::array<uint32_t, 256> table = []() {
        std::array<uint32_t, 256> t = {};
        for (uint32_t i = 0; i < 256; ++i)
        {
            uint32_t c = i;
            for (int bit = 0; bit < 8; ++bit)
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            t[i] = c;
        }
        return t;
    }();
    return table;
}

uint32_t Crc32(const uint8_t* data, size_t size)
{
    const std::array<uint32_t, 256>& table = CrcTable();
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < size; ++i)
        c = table[(c ^ data[i]) & 0xFFu] ^ (c >> 8);
    return c ^ 0xFFFFFFFFu;
}

// ---------------------------------------------------------------------------
// Blowfish (ECB, 8-byte blocks).  Pi tables in MapRenderBlowfish.h.
// ---------------------------------------------------------------------------
struct Blowfish
{
    uint32_t p[18] = {};
    uint32_t s[4][256] = {};
};

inline uint32_t BfF(const Blowfish& key, uint32_t x)
{
    const uint32_t a = key.s[0][(x >> 24) & 0xFF];
    const uint32_t b = key.s[1][(x >> 16) & 0xFF];
    const uint32_t c = key.s[2][(x >> 8) & 0xFF];
    const uint32_t d = key.s[3][x & 0xFF];
    return ((a + b) ^ c) + d;
}

void BfEncipher(const Blowfish& key, uint32_t& xl, uint32_t& xr)
{
    uint32_t left = xl;
    uint32_t right = xr;
    left ^= key.p[0];
    for (int i = 1; i < 17; i += 2)
    {
        right ^= BfF(key, left) ^ key.p[i];
        left ^= BfF(key, right) ^ key.p[i + 1];
    }
    right ^= key.p[17];
    xl = right;
    xr = left;
}

void BfDecipher(const Blowfish& key, uint32_t& xl, uint32_t& xr)
{
    uint32_t left = xl;
    uint32_t right = xr;
    left ^= key.p[17];
    for (int i = 16; i > 0; i -= 2)
    {
        right ^= BfF(key, left) ^ key.p[i];
        left ^= BfF(key, right) ^ key.p[i - 1];
    }
    right ^= key.p[0];
    xl = right;
    xr = left;
}

void BfSetKey(Blowfish& key, const uint8_t* data, size_t size)
{
    memcpy(key.p, bf::kP, sizeof(key.p));
    memcpy(key.s, bf::kS, sizeof(key.s));

    size_t pos = 0;
    auto nextByte = [&]() -> uint32_t {
        if (size == 0)
            return 0;
        const uint32_t v = data[pos];
        pos = (pos + 1) % size;
        return v;
    };
    for (int i = 0; i < 18; ++i)
    {
        const uint32_t value = (nextByte() << 24) | (nextByte() << 16) | (nextByte() << 8) | nextByte();
        key.p[i] ^= value;
    }

    uint32_t left = 0;
    uint32_t right = 0;
    for (int i = 0; i < 18; i += 2)
    {
        BfEncipher(key, left, right);
        key.p[i] = left;
        key.p[i + 1] = right;
    }
    for (int box = 0; box < 4; ++box)
    {
        for (int i = 0; i < 256; i += 2)
        {
            BfEncipher(key, left, right);
            key.s[box][i] = left;
            key.s[box][i + 1] = right;
        }
    }
}

// OpenSSL's BF_ecb_encrypt semantics: both halves are big-endian.
void BfDecipherBlock(const Blowfish& key, const uint8_t in[8], uint8_t out[8])
{
    uint32_t left = (static_cast<uint32_t>(in[0]) << 24) | (static_cast<uint32_t>(in[1]) << 16) |
                    (static_cast<uint32_t>(in[2]) << 8) | static_cast<uint32_t>(in[3]);
    uint32_t right = (static_cast<uint32_t>(in[4]) << 24) | (static_cast<uint32_t>(in[5]) << 16) |
                     (static_cast<uint32_t>(in[6]) << 8) | static_cast<uint32_t>(in[7]);
    BfDecipher(key, left, right);
    out[0] = static_cast<uint8_t>(left >> 24);
    out[1] = static_cast<uint8_t>(left >> 16);
    out[2] = static_cast<uint8_t>(left >> 8);
    out[3] = static_cast<uint8_t>(left);
    out[4] = static_cast<uint8_t>(right >> 24);
    out[5] = static_cast<uint8_t>(right >> 16);
    out[6] = static_cast<uint8_t>(right >> 8);
    out[7] = static_cast<uint8_t>(right);
}

// ---------------------------------------------------------------------------
// 40-byte modular exponentiation, e = 0x10001 (the YR MIX key transform).
// Little-endian base-2^32 limbs, no external bignum library.
// ---------------------------------------------------------------------------
using Big = std::vector<uint32_t>;

Big BigFromBytesBE(const uint8_t* data, size_t size)
{
    Big value;
    value.reserve(size / 4 + 1);
    for (size_t i = 0; i < size; i += 4)
    {
        uint32_t word = 0;
        for (size_t b = 0; b < 4 && i + b < size; ++b)
            word |= static_cast<uint32_t>(data[size - 1 - (i + b)]) << (8 * b);
        value.push_back(word);
    }
    while (!value.empty() && value.back() == 0)
        value.pop_back();
    return value;
}

void BigToBytesBE(const Big& value, std::vector<uint8_t>& out)
{
    out.clear();
    // The modulus is 40 bytes; callers pad/truncate to that width themselves.
    if (value.empty())
        return;
    int bits = static_cast<int>(value.size() * 32);
    while (bits > 1 && ((value[static_cast<size_t>((bits - 1) / 32)] >> ((bits - 1) % 32)) & 1u) == 0)
        --bits;
    const int bytes = (bits + 7) / 8;
    out.resize(static_cast<size_t>(bytes));
    for (int i = 0; i < bytes; ++i)
    {
        const int word = i / 4;
        const int shift = (i % 4) * 8;
        out[static_cast<size_t>(bytes - 1 - i)] = static_cast<uint8_t>((value[static_cast<size_t>(word)] >> shift) & 0xFF);
    }
}

bool BigIsZero(const Big& value)
{
    for (uint32_t word : value)
    {
        if (word)
            return false;
    }
    return true;
}

int BigCompare(const Big& a, const Big& b)
{
    const size_t size = std::max(a.size(), b.size());
    for (size_t i = size; i-- > 0;)
    {
        const uint32_t av = i < a.size() ? a[i] : 0;
        const uint32_t bv = i < b.size() ? b[i] : 0;
        if (av != bv)
            return av < bv ? -1 : 1;
    }
    return 0;
}

void BigSubInPlace(Big& a, const Big& b)
{
    int64_t borrow = 0;
    for (size_t i = 0; i < a.size(); ++i)
    {
        const int64_t bv = i < b.size() ? b[i] : 0;
        int64_t value = static_cast<int64_t>(a[i]) - bv - borrow;
        borrow = 0;
        if (value < 0)
        {
            value += 0x100000000LL;
            borrow = 1;
        }
        a[i] = static_cast<uint32_t>(value);
    }
    while (!a.empty() && a.back() == 0)
        a.pop_back();
}

Big BigMultiply(const Big& a, const Big& b)
{
    if (a.empty() || b.empty())
        return Big();
    Big out(a.size() + b.size() + 1, 0);
    for (size_t i = 0; i < a.size(); ++i)
    {
        uint64_t carry = 0;
        for (size_t j = 0; j < b.size(); ++j)
        {
            const uint64_t cur = static_cast<uint64_t>(a[i]) * b[j] + out[i + j] + carry;
            out[i + j] = static_cast<uint32_t>(cur);
            carry = cur >> 32;
        }
        size_t k = i + b.size();
        while (carry && k < out.size())
        {
            const uint64_t cur = static_cast<uint64_t>(out[k]) + carry;
            out[k] = static_cast<uint32_t>(cur);
            carry = cur >> 32;
            ++k;
        }
    }
    while (!out.empty() && out.back() == 0)
        out.pop_back();
    return out;
}

// product mod modulus, by bit-wise long division (a few hundred iterations).
Big BigMulMod(const Big& a, const Big& b, const Big& modulus)
{
    const Big product = BigMultiply(a, b);
    Big remainder(modulus.size() + 1, 0);
    for (size_t i = product.size() * 32; i-- > 0;)
    {
        const uint32_t bit = (product[i / 32] >> (i % 32)) & 1u;
        uint32_t carry = bit;
        for (size_t w = 0; w < remainder.size(); ++w)
        {
            const uint32_t next = remainder[w] >> 31;
            remainder[w] = (remainder[w] << 1) | carry;
            carry = next;
        }
        if (BigCompare(remainder, modulus) >= 0)
            BigSubInPlace(remainder, modulus);
    }
    return remainder;
}

// y = base ^ 0x10001 mod modulus, returned as a 40-byte big-endian block.
void RsaTransform40(const uint8_t block[40], uint8_t out[40])
{
    static const uint8_t kModulus[40] = {
        0x51, 0xbc, 0xda, 0x08, 0x6d, 0x39, 0xfc, 0xe4, 0x56, 0x51, 0x60, 0xd6, 0x51, 0x71, 0x3f, 0xa2,
        0xe8, 0xaa, 0x54, 0xfa, 0x66, 0x82, 0xb0, 0x4a, 0xab, 0xdd, 0x0e, 0x6a, 0xf8, 0xb0, 0xc1, 0xe6,
        0xd1, 0xfb, 0x4f, 0x3d, 0xaa, 0x43, 0x7f, 0x15,
    };
    // FA2sp\Ext\CLoading\Body.MixManager.cpp:235-268: mod 0x51bcda08..., e 0x10001.
    const Big modulus = BigFromBytesBE(kModulus, sizeof(kModulus));
    const Big base = BigFromBytesBE(block, 40);

    // e = 0x10001 = 2^16 + 1  ->  square 16 times, then multiply by base once.
    Big value = base;
    for (int i = 0; i < 16; ++i)
    {
        value = BigMulMod(value, value, modulus);
        while (!value.empty() && value.back() == 0)
            value.pop_back();
    }
    value = BigMulMod(value, base, modulus);
    while (!value.empty() && value.back() == 0)
        value.pop_back();

    memset(out, 0, 40);
    std::vector<uint8_t> bytes;
    BigToBytesBE(value, bytes);
    if (bytes.size() > 40)
        bytes.erase(bytes.begin(), bytes.begin() + static_cast<ptrdiff_t>(bytes.size() - 40));
    memcpy(out + (40 - bytes.size()), bytes.data(), bytes.size());
}

// 80-byte keySource -> 56-byte Blowfish key (mixlib.py bf_key).
void DeriveBlowfishKey(const uint8_t keySource[80], uint8_t key[56])
{
    std::vector<uint8_t> collected;
    collected.reserve(78);
    for (int i = 0; i < 2; ++i)
    {
        uint8_t block[40];
        memcpy(block, keySource + i * 40, 40);
        std::reverse(block, block + 40);

        uint8_t transformed[40];
        RsaTransform40(block, transformed);
        for (int j = 0; j < 39; ++j)
            collected.push_back(transformed[39 - j]);
    }
    collected.resize(56);
    memcpy(key, collected.data(), 56);
}

// ---------------------------------------------------------------------------
// MIX archives
// ---------------------------------------------------------------------------
struct MixEntry
{
    uint32_t id = 0;
    uint32_t offset = 0;
    uint32_t size = 0;
};

enum class MixHeader : int
{
    Plain = 0,      // 6-byte header, 12-byte entries
    Checksum = 1,   // 10-byte header with the body size
    Encrypted = 2,  // 84-byte header + 80-byte keySource, Blowfish ECB index
};

struct Archive
{
    std::string path;      // ANSI copy for logging
    std::wstring wpath;    // the real (possibly Chinese) path
    std::string label;     // "game/RA2.MIX" or "game/ra2.mix::isourb.mix"
    bool editor = false;
    uint64_t base = 0;     // absolute offset of the archive inside wpath
    uint32_t dataStart = 0;
    uint32_t size = 0;     // archive byte length
    uint32_t flags = 0;
    MixHeader header = MixHeader::Plain;
    std::vector<MixEntry> entries;
    FILE* file = nullptr;

    ~Archive()
    {
        if (file)
            fclose(file);
    }
};

struct FindLocation
{
    uint32_t archive = 0;
    uint32_t entry = 0;
};

// ---------------------------------------------------------------------------
// A mutable, order-preserving INI document.  Same key semantics as
// MapRenderIni.h (case-insensitive names, file order kept) but writable, so
// ReadIni can merge fa2extra_<name> and synthesise the NewMarbleMadness
// sections exactly like FA2sp's CLoading_LoadTSINI hook
// (FA2sp\Miscs\Hooks.INI.cpp:703-823).
// ---------------------------------------------------------------------------
class IniDoc
{
public:
    void Parse(std::string_view text)
    {
        sections_.clear();
        lookup_.clear();
        std::string section;
        size_t pos = 0;
        while (pos <= text.size())
        {
            size_t end = text.find('\n', pos);
            if (end == std::string_view::npos)
                end = text.size();
            std::string_view line = text.substr(pos, end - pos);
            pos = end + 1;
            if (!line.empty() && line.back() == '\r')
                line.remove_suffix(1);
            const size_t first = line.find_first_not_of(" \t");
            if (first == std::string_view::npos)
                continue;
            if (line[first] == ';' || line[first] == '#')
                continue;
            if (line[first] == '[')
            {
                const size_t close = line.find(']', first);
                if (close == std::string_view::npos)
                    continue;
                section.assign(line.substr(first + 1, close - first - 1));
                EnsureSection(section);
                continue;
            }
            const size_t eq = line.find('=', first);
            if (eq == std::string_view::npos || section.empty())
                continue;
            std::string name(line.substr(first, eq - first));
            while (!name.empty() && (name.back() == ' ' || name.back() == '\t'))
                name.pop_back();
            size_t valueStart = eq + 1;
            while (valueStart < line.size() && (line[valueStart] == ' ' || line[valueStart] == '\t'))
                ++valueStart;
            const int index = FindSection(section);
            if (index < 0)
                continue;
            Section& target = sections_[static_cast<size_t>(index)];
            const std::string upper = UpperAscii(name);
            const auto it = target.keys.find(upper);
            if (it == target.keys.end())
            {
                target.keys[upper] = target.items.size();
                target.items.push_back(std::make_pair(name, std::string(line.substr(valueStart))));
            }
            else
            {
                target.items[it->second].second.assign(line.substr(valueStart));
            }
        }
    }

    bool HasSection(std::string_view name) const { return FindSection(name) >= 0; }

    std::string Get(std::string_view section, std::string_view key, std::string fallback = std::string()) const
    {
        const int index = FindSection(section);
        if (index < 0)
            return fallback;
        const Section& target = sections_[static_cast<size_t>(index)];
        const auto it = target.keys.find(UpperAscii(key));
        return it == target.keys.end() ? fallback : target.items[it->second].second;
    }

    void Set(std::string_view section, std::string_view key, const std::string& value)
    {
        const int index = EnsureSection(section);
        Section& target = sections_[static_cast<size_t>(index)];
        const std::string upper = UpperAscii(key);
        const auto it = target.keys.find(upper);
        if (it == target.keys.end())
        {
            target.keys[upper] = target.items.size();
            target.items.push_back(std::make_pair(std::string(key), value));
        }
        else
        {
            target.items[it->second].second = value;
        }
    }

    // Every key of `section` in file order (used by the NewMarbleMadness copy).
    std::vector<std::pair<std::string, std::string>> Items(std::string_view section) const
    {
        const int index = FindSection(section);
        if (index < 0)
            return {};
        return sections_[static_cast<size_t>(index)].items;
    }

    void MergeOver(const IniDoc& other)
    {
        for (const Section& section : other.sections_)
        {
            const int index = EnsureSection(section.name);
            Section& target = sections_[static_cast<size_t>(index)];
            for (const auto& item : section.items)
            {
                const std::string upper = UpperAscii(item.first);
                const auto it = target.keys.find(upper);
                if (it == target.keys.end())
                {
                    target.keys[upper] = target.items.size();
                    target.items.push_back(item);
                }
                else
                {
                    target.items[it->second].second = item.second;
                }
            }
        }
    }

    // FA2sp Hooks.INI.cpp:784-820 - NewMarbleMadness names a section that is
    // appended after the last TileSet and wired up through MarbleMadness.
    void ApplyNewMarbleMadness()
    {
        int count = 0;
        for (;; ++count)
        {
            char name[32];
            sprintf_s(name, "TileSet%04d", count);
            if (!HasSection(name))
                break;
        }
        if (count <= 0)
            return;

        std::vector<std::pair<int, std::string>> newMarbles;
        for (int i = 0; i < count; ++i)
        {
            char name[32];
            sprintf_s(name, "TileSet%04d", i);
            const std::string target = Get(name, "NewMarbleMadness");
            if (!target.empty())
                newMarbles.emplace_back(i, target);
        }
        if (newMarbles.empty())
            return;

        int next = count;
        for (const auto& item : newMarbles)
        {
            char oldName[32];
            char newName[32];
            sprintf_s(oldName, "TileSet%04d", item.first);
            sprintf_s(newName, "TileSet%04d", next);
            Set(oldName, "MarbleMadness", std::to_string(next));

            const std::string palette = Get(item.second, "CustomPalette", "iso");
            Set(newName, "CustomPalette", palette);
            for (const auto& entry : Items(item.second))
                Set(newName, entry.first, entry.second);
            ++next;
        }
    }

    std::string Text() const
    {
        std::string out;
        for (const Section& section : sections_)
        {
            out += '[';
            out += section.name;
            out += "]\n";
            for (const auto& item : section.items)
            {
                out += item.first;
                out += '=';
                out += item.second;
                out += '\n';
            }
            out += '\n';
        }
        return out;
    }

private:
    struct Section
    {
        std::string name;
        std::vector<std::pair<std::string, std::string>> items;
        std::unordered_map<std::string, size_t> keys;
    };

    int FindSection(std::string_view name) const
    {
        const auto it = lookup_.find(UpperAscii(name));
        return it == lookup_.end() ? -1 : static_cast<int>(it->second);
    }

    int EnsureSection(std::string_view name)
    {
        const std::string upper = UpperAscii(name);
        const auto it = lookup_.find(upper);
        if (it != lookup_.end())
            return static_cast<int>(it->second);
        const int index = static_cast<int>(sections_.size());
        lookup_[upper] = static_cast<size_t>(index);
        Section section;
        section.name.assign(name);
        sections_.push_back(std::move(section));
        return index;
    }

    std::vector<Section> sections_;
    std::unordered_map<std::string, size_t> lookup_;
};

bool IsTheaterIniName(const std::string& base)
{
    static const char* kNames[] = {
        "temperatmd.ini", "temperat.ini", "snowmd.ini", "snow.ini", "urbanmd.ini", "urban.ini",
        "urbannmd.ini", "urbann.ini", "lunarmd.ini", "lunar.ini", "desertmd.ini", "desert.ini",
    };
    const std::string upper = UpperAscii(BaseName(base));
    for (const char* name : kNames)
    {
        if (upper == UpperAscii(name))
            return true;
    }
    return false;
}

template<typename ReadInclude>
void ApplyIniIncludes(IniDoc& document, std::string_view section, ReadInclude readInclude)
{
    std::unordered_set<std::string> visited;
    auto pending = document.Items(section);
    for (size_t i = 0; i < pending.size(); ++i)
    {
        std::string file = pending[i].second;
        file.resize(std::min(file.size(), file.find(';')));
        const size_t first = file.find_first_not_of(" \t");
        if (first == std::string::npos)
            continue;
        file = file.substr(first, file.find_last_not_of(" \t") - first + 1);
        if (!visited.insert(UpperAscii(file)).second)
            continue;
        std::string text;
        if (!readInclude(file, text))
            continue;
        IniDoc next;
        next.Parse(text);
        const auto children = next.Items(section);
        pending.insert(pending.end(), children.begin(), children.end());
        document.MergeOver(next);
    }
}

// The INIs FA2sp applies its fa2extra_<name> companion to (Hooks.INI.cpp:753).
bool IsFa2ExtraTarget(const std::string& base)
{
    if (UpperAscii(base).find("FA2EXTRA_") != std::string::npos)
        return false;
    return IsTheaterIniName(base) || UpperAscii(base) == "RULESMD.INI" || UpperAscii(base) == "RULES.INI" ||
           UpperAscii(base) == "ARTMD.INI" || UpperAscii(base) == "ART.INI" ||
           UpperAscii(base) == "SOUNDMD.INI" || UpperAscii(base) == "SOUND.INI" ||
           UpperAscii(base) == "EVAMD.INI" || UpperAscii(base) == "EVA.INI" ||
           UpperAscii(base) == "THEMEMD.INI" || UpperAscii(base) == "THEME.INI" ||
           UpperAscii(base) == "AIMD.INI" || UpperAscii(base) == "AI.INI";
}

// ---------------------------------------------------------------------------
// TMP / SHP decoding helpers
// ---------------------------------------------------------------------------
void ComputeRanges(const std::vector<uint8_t>& pixels, int width, int height,
                   std::vector<ValidRange>& ranges, bool& anyOpaque)
{
    ranges.assign(static_cast<size_t>(height), ValidRange{ static_cast<int16_t>(width - 1), 0 });
    anyOpaque = false;
    for (int y = 0; y < height; ++y)
    {
        int first = -1;
        int last = -1;
        const uint8_t* row = pixels.data() + static_cast<size_t>(y) * static_cast<size_t>(width);
        for (int x = 0; x < width; ++x)
        {
            if (row[x] != 0)
            {
                if (first < 0)
                    first = x;
                last = x;
            }
        }
        if (first >= 0)
        {
            ranges[static_cast<size_t>(y)].First = static_cast<int16_t>(first);
            ranges[static_cast<size_t>(y)].Last = static_cast<int16_t>(last);
            anyOpaque = true;
        }
    }
}

// One row of a TS TMP diamond: 4*(y+1) pixels down to the middle, then
// 4*(cy-1-y) back down to zero.  Verified against tmp_ts_draw.
int TmpRowWidth(int y, int cy)
{
    if (y < cy / 2)
        return 4 * (y + 1);
    return 4 * (cy - 1 - y);
}

// Westwood LCW (the SHP "compression 3" format, XCC decode3).
bool DecodeShpLcw3(const uint8_t* data, size_t size, int width, int height, std::vector<uint8_t>& out)
{
    out.assign(static_cast<size_t>(width) * static_cast<size_t>(height), 0);
    size_t pos = 0;
    size_t write = 0;
    for (int y = 0; y < height; ++y)
    {
        if (pos + 2 > size)
            return false;
        int count = static_cast<int>(U16(data + pos)) - 2;
        pos += 2;
        if (count < 0)
            return false;
        int x = 0;
        while (count-- > 0)
        {
            if (pos >= size || write >= out.size())
                return false;
            const int value = data[pos++];
            if (value != 0)
            {
                ++x;
                out[write++] = static_cast<uint8_t>(value);
            }
            else
            {
                --count;
                if (pos >= size)
                    return false;
                int run = data[pos++];
                if (x + run > width)
                    run = width - x;
                if (run < 0)
                    run = 0;
                x += run;
                while (run-- > 0)
                    out[write++] = 0;
            }
        }
        // A well-formed row ends exactly at the row's right edge.
        if (x < width && write + (width - x) <= out.size())
            write += static_cast<size_t>(width - x);
    }
    return true;
}

}   // namespace

// ===========================================================================
// MapRenderModel helpers this translation unit owns (image/tile construction
// lives on the "data in" side; the drawing half only reads them).
// ===========================================================================
void IndexedImage::Rebuild()
{
    ranges.assign(static_cast<size_t>(fullHeight), ValidRange{ static_cast<int16_t>(fullWidth - 1), 0 });
    int minX = fullWidth;
    int minY = fullHeight;
    int maxX = -1;
    int maxY = -1;
    for (int y = 0; y < fullHeight; ++y)
    {
        const size_t offset = static_cast<size_t>(y) * static_cast<size_t>(fullWidth);
        int first = -1;
        int last = -1;
        for (int x = 0; x < fullWidth; ++x)
        {
            if (pixels[offset + static_cast<size_t>(x)] != 0)
            {
                if (first < 0)
                    first = x;
                last = x;
            }
        }
        if (first >= 0)
        {
            ranges[static_cast<size_t>(y)].First = static_cast<int16_t>(first);
            ranges[static_cast<size_t>(y)].Last = static_cast<int16_t>(last);
            minX = std::min(minX, first);
            maxX = std::max(maxX, last);
            minY = std::min(minY, y);
            maxY = std::max(maxY, y);
        }
    }
    empty = maxX < 0;
    if (empty)
    {
        validX = 0;
        validY = 0;
        validWidth = 0;
        validHeight = 0;
    }
    else
    {
        validX = static_cast<int16_t>(minX);
        validY = static_cast<int16_t>(minY);
        validWidth = static_cast<int16_t>(maxX - minX + 1);
        validHeight = static_cast<int16_t>(maxY - minY + 1);
    }
}

const Palette* TileSetDb::PaletteForSet(int set) const
{
    const auto it = tileSetPalettes.find(set);
    return it == tileSetPalettes.end() ? nullptr : it->second;
}

// ===========================================================================
// MixNameId - Westwood CRC name id (uppercase + the 4-byte tail patch).
// ===========================================================================
uint32_t MixNameId(std::string_view name)
{
    std::string upper = UpperAscii(name);
    const size_t remainder = upper.size() % 4;
    if (remainder != 0)
    {
        const char repeat = upper[upper.size() - remainder];
        upper.push_back(static_cast<char>(remainder));
        for (size_t i = 0; i < 3 - remainder; ++i)
            upper.push_back(repeat);
    }
    return Crc32(reinterpret_cast<const uint8_t*>(upper.data()), upper.size());
}

// ===========================================================================
// AssetLayer
// ===========================================================================
struct AssetLayer::Impl
{
    std::wstring exeDir;
    std::wstring gameRoot;
    std::vector<std::wstring> extraDirectories;
    std::vector<std::wstring> editorDirectories;
    std::unordered_set<std::string> ignoredMixes;
    std::unordered_map<std::string, std::vector<std::string>> nestedMixes;
    std::string editorIni;
    bool allowIniIncludes = false;
    bool aresIncludes = false;
    std::vector<std::unique_ptr<Archive>> archives;
    std::unordered_map<uint32_t, FindLocation> index;   // id -> first archive that has it
    std::unordered_map<uint32_t, FindLocation> editorIndex;
    std::unordered_map<std::string, std::unique_ptr<Palette>> palettes;
    std::unordered_map<std::string, std::shared_ptr<IndexedImage>> shpFrames;

    bool ReadAt(Archive& archive, uint64_t absolute, void* destination, size_t length)
    {
        if (!archive.file)
            archive.file = _wfopen(archive.wpath.c_str(), L"rb");
        if (!archive.file)
            return false;
        if (_fseeki64(archive.file, static_cast<int64_t>(absolute), SEEK_SET) != 0)
            return false;
        return fread(destination, 1, length, archive.file) == length;
    }

    bool ReadArchiveBytes(Archive& archive, uint32_t offset, uint32_t length, std::vector<uint8_t>& out)
    {
        if (offset + static_cast<uint64_t>(length) > static_cast<uint64_t>(archive.size))
            return false;
        out.resize(length);
        if (length == 0)
            return true;
        return ReadAt(archive, archive.base + offset, out.data(), length);
    }

    // unpack_mix (Body.MixManager.cpp:270) on top of a file range.
    bool ParseArchive(Archive& archive, std::string* error)
    {
        uint8_t head[92] = {};
        const size_t headBytes = archive.size < sizeof(head) ? archive.size : sizeof(head);
        if (headBytes < 6 || !ReadAt(archive, archive.base, head, headBytes))
        {
            if (error)
                *error = "MIX header truncated";
            return false;
        }

        const uint16_t classic = U16(head);
        uint32_t count = 0;
        uint32_t headerSize = 0;
        std::vector<uint8_t> indexBytes;

        if (classic != 0)
        {
            archive.header = MixHeader::Plain;
            archive.flags = 0;
            count = classic;
            headerSize = 6;
        }
        else
        {
            archive.flags = static_cast<uint32_t>(U16(head + 2)) << 16;
            if ((archive.flags & kMixFlagEncrypted) != 0)
            {
                archive.header = MixHeader::Encrypted;
                if (headBytes < 84)
                {
                    if (error)
                        *error = "encrypted MIX header truncated";
                    return false;
                }
                Blowfish key;
                uint8_t keyBytes[56];
                DeriveBlowfishKey(head + 4, keyBytes);
                BfSetKey(key, keyBytes, sizeof(keyBytes));

                uint8_t firstEncrypted[8] = {};
                if (!ReadAt(archive, archive.base + 84, firstEncrypted, 8))
                {
                    if (error)
                        *error = "encrypted MIX index truncated";
                    return false;
                }
                uint8_t firstPlain[8];
                BfDecipherBlock(key, firstEncrypted, firstPlain);
                count = U16(firstPlain);
                if (count == 0 || count > 100000)
                {
                    if (error)
                        *error = "encrypted MIX entry count out of range";
                    return false;
                }
                const uint32_t indexLength = 6 + 12 * count;
                const uint32_t blocks = (indexLength + 7) / 8;
                std::vector<uint8_t> encrypted(static_cast<size_t>(blocks) * 8, 0);
                if (!ReadAt(archive, archive.base + 84, encrypted.data(), encrypted.size()))
                {
                    if (error)
                        *error = "encrypted MIX index truncated";
                    return false;
                }
                indexBytes.resize(static_cast<size_t>(blocks) * 8);
                for (size_t offset = 0; offset < encrypted.size(); offset += 8)
                    BfDecipherBlock(key, encrypted.data() + offset, indexBytes.data() + offset);
                indexBytes.resize(indexLength);
                indexBytes.erase(indexBytes.begin(), indexBytes.begin() + 6);
                headerSize = 84 + blocks * 8;
            }
            else
            {
                archive.header = MixHeader::Checksum;
                count = U16(head + 4);
                headerSize = 10;
            }
        }

        if (archive.header != MixHeader::Encrypted)
        {
            if (count == 0 || count > 100000)
            {
                if (error)
                    *error = "MIX entry count out of range";
                return false;
            }
            const uint32_t indexLength = 12 * count;
            if (static_cast<uint64_t>(headerSize) + indexLength > archive.size)
            {
                if (error)
                    *error = "MIX index out of range";
                return false;
            }
            indexBytes.resize(indexLength);
            if (!ReadAt(archive, archive.base + headerSize, indexBytes.data(), indexLength))
            {
                if (error)
                    *error = "MIX index truncated";
                return false;
            }
        }

        // The encrypted variant already folded its index into `headerSize`;
        // the plain/checksum variants still have to skip the 12-byte entries.
        archive.dataStart = archive.header == MixHeader::Encrypted
                                ? headerSize
                                : headerSize + 12 * static_cast<uint32_t>(count);
        archive.entries.clear();
        archive.entries.reserve(count);
        for (uint32_t i = 0; i < count; ++i)
        {
            const uint8_t* record = indexBytes.data() + static_cast<size_t>(i) * 12;
            MixEntry entry;
            entry.id = U32(record);
            entry.offset = U32(record + 4);
            entry.size = U32(record + 8);
            if (static_cast<uint64_t>(archive.dataStart) + entry.offset + entry.size > archive.size)
            {
                // A corrupt / encrypted-elsewhere entry: keep the id but drop the body.
                entry.size = 0;
            }
            archive.entries.push_back(entry);
        }
        return true;
    }

    void IndexArchive(Archive& archive)
    {
        const uint32_t archiveIndex = static_cast<uint32_t>(archives.size() - 1);
        for (uint32_t i = 0; i < archive.entries.size(); ++i)
        {
            const auto id = archive.entries[i].id;
            const FindLocation location{archiveIndex, i};
            index.emplace(id, location);
            if (archive.editor)
                editorIndex.emplace(id, location);
        }
    }

    bool AddTopArchive(const std::wstring& path, const std::string& label, std::string* error, bool editor)
    {
        auto archive = std::make_unique<Archive>();
        archive->wpath = path;
        archive->path = PathToUtf8(path);
        archive->label = label;
        archive->editor = editor;
        archive->base = 0;
        FILE* file = nullptr;
        if (_wfopen_s(&file, path.c_str(), L"rb") != 0 || !file)
        {
            if (error)
                *error = "cannot open " + archive->path;
            return false;
        }
        _fseeki64(file, 0, SEEK_END);
        const int64_t size = _ftelli64(file);
        fclose(file);
        if (size <= 0)
        {
            if (error)
                *error = "empty archive " + archive->path;
            return false;
        }
        archive->size = static_cast<uint32_t>(size);
        if (!ParseArchive(*archive, error))
            return false;
        archives.push_back(std::move(archive));
        IndexArchive(*archives.back());
        return true;
    }

    bool AddNestedArchive(Archive& parent, const MixEntry& entry, const std::string& label, std::string* error)
    {
        auto archive = std::make_unique<Archive>();
        archive->wpath = parent.wpath;
        archive->path = parent.path;
        archive->label = label;
        archive->editor = parent.editor;
        archive->base = parent.base + parent.dataStart + entry.offset;
        archive->size = entry.size;
        if (archive->size < 6)
        {
            if (error)
                *error = "nested archive too small: " + label;
            return false;
        }
        if (!ParseArchive(*archive, error))
            return false;
        archives.push_back(std::move(archive));
        IndexArchive(*archives.back());
        return true;
    }

    // CLoadingExt::InitMixFilesFix's LoadMixFile(name, 0): a loose file wins,
    // otherwise the name is looked up in the archives opened so far (that is
    // how ra2.mix::isourb.mix and friends get opened).
    void LoadRegisteredChildren(const std::string& name, Archive& parent)
    {
        const auto children = nestedMixes.find(UpperAscii(BaseName(name)));
        if (children == nestedMixes.end())
            return;
        for (const std::string& child : children->second)
        {
            const uint32_t id = MixNameId(BaseName(child));
            const auto entry = std::find_if(parent.entries.begin(), parent.entries.end(),
                [id](const MixEntry& item) { return item.id == id; });
            if (entry != parent.entries.end() && AddNestedArchive(parent, *entry, parent.label + "::" + child, nullptr))
                LoadRegisteredChildren(child, *archives.back());
        }
    }

    bool AddRegisteredMix(const std::wstring& path, const std::string& name, const std::string& label,
                          bool editor = false)
    {
        std::string error;
        if (!AddTopArchive(path, label, &error, editor))
        {
            DebugLog("[assets] %s failed: %s", label.c_str(), error.c_str());
            return false;
        }
        LoadRegisteredChildren(name, *archives.back());
        return true;
    }

    bool AddByName(const std::string& name)
    {
        if (ignoredMixes.count(UpperAscii(name)))
            return false;
        const std::wstring loose = gameRoot + L"\\" + Widen(name);
        if (FileExists(loose))
            return AddRegisteredMix(loose, name, "game/" + name);
        const uint32_t id = MixNameId(name);
        for (size_t a = 0; a < archives.size(); ++a)
        {
            Archive& archive = *archives[a];
            for (const MixEntry& entry : archive.entries)
            {
                if (entry.id != id || entry.size == 0)
                    continue;
                std::string error;
                const std::string label = archive.label + "::" + name;
                if (AddNestedArchive(archive, entry, label, &error))
                {
                    DebugLog("[assets] %-28s nested in %s", name.c_str(), archive.label.c_str());
                    LoadRegisteredChildren(name, *archives.back());
                    return true;
                }
                DebugLog("[assets] %-28s FAILED nested (%s)", name.c_str(), error.c_str());
                return false;
            }
        }
        DebugLog("[assets] %-28s not found", name.c_str());
        return false;
    }

    void AddGlob(const std::wstring& pattern)
    {
        WIN32_FIND_DATAW data;
        HANDLE handle = ::FindFirstFileW(pattern.c_str(), &data);
        if (handle == INVALID_HANDLE_VALUE)
            return;
        do
        {
            if ((data.dwFileAttributes & (FILE_ATTRIBUTE_DIRECTORY | FILE_ATTRIBUTE_HIDDEN | FILE_ATTRIBUTE_SYSTEM |
                                          FILE_ATTRIBUTE_TEMPORARY)) != 0)
                continue;
            AddByName(NarrowAscii(data.cFileName));
        } while (::FindNextFileW(handle, &data));
        ::FindClose(handle);
    }

    bool ReadRange(const Archive& archive, const MixEntry& entry, std::vector<uint8_t>& out)
    {
        out.resize(entry.size);
        if (entry.size == 0)
            return true;
        return ReadAt(const_cast<Archive&>(archive), archive.base + archive.dataStart + entry.offset,
                      out.data(), entry.size);
    }

    FindLocation LocateId(uint32_t id, AssetSource source = AssetSource::Default) const
    {
        const auto& lookup = source == AssetSource::Editor ? editorIndex : index;
        const auto it = lookup.find(id);
        return it == lookup.end() ? FindLocation{ 0xFFFFFFFFu, 0 } : it->second;
    }
};

AssetLayer& AssetLayer::Get()
{
    static AssetLayer instance;
    return instance;
}

AssetLayer::AssetLayer()
    : impl_(new Impl())
{
}

AssetLayer::~AssetLayer() = default;

bool AssetLayer::Configure(const std::wstring& exeDir, const std::wstring& gameRoot, std::string* error)
{
    impl_->exeDir = TrimTrailingSlash(exeDir);
    impl_->gameRoot = TrimTrailingSlash(gameRoot);
    impl_->archives.clear();
    impl_->index.clear();
    impl_->editorIndex.clear();
    impl_->editorDirectories.clear();
    impl_->palettes.clear();
    impl_->shpFrames.clear();
    impl_->extraDirectories.clear();
    impl_->ignoredMixes.clear();
    impl_->nestedMixes.clear();
    missing_.clear();

    auto directoryExists = [](const std::wstring& dir) {
        const DWORD attr = ::GetFileAttributesW((dir + L"\\.").c_str());
        return !dir.empty() && attr != INVALID_FILE_ATTRIBUTES && (attr & FILE_ATTRIBUTE_DIRECTORY);
    };
    if (!directoryExists(impl_->exeDir))
    {
        if (error)
            *error = "editor directory does not exist (pass --fa2-root)";
        return false;
    }

    if (impl_->gameRoot.empty())
    {
        // [TS] Exe=<game dir>\ra2md.mix in <exeDir>\FinalAlert.ini.
        std::string text;
        std::wstring root;
        if (ReadAnsiTextFile(impl_->exeDir + L"\\FinalAlert.ini", text))
        {
            const std::string upper = UpperAscii(text);
            const size_t section = upper.find("[TS]");
            if (section != std::string::npos)
            {
                const size_t line = upper.find("\n", section);
                const size_t exe = upper.find("EXE=", line == std::string::npos ? section : line);
                if (exe != std::string::npos)
                {
                    const size_t end = text.find_first_of("\r\n", exe);
                    std::string value = text.substr(exe + 4, end == std::string::npos ? std::string::npos : end - exe - 4);
                    const size_t slash = value.find_last_of("\\/");
                    if (slash != std::string::npos)
                        root = TrimTrailingSlash(AnsiToWide(value.substr(0, slash)));
                }
            }
        }
        impl_->gameRoot = root;
    }
    if (impl_->gameRoot.empty())
    {
        if (error)
            *error = "asset game root is empty (pass --game-root or set [TS] Exe in FinalAlert.ini)";
        return false;
    }
    if (!directoryExists(impl_->gameRoot))
    {
        if (error)
            *error = "game directory does not exist (check --game-root or FinalAlert.ini)";
        return false;
    }
    DebugLog("[assets] exeDir=%s", impl_->exeDir.empty() ? "?" : PathToUtf8(impl_->exeDir).c_str());
    DebugLog("[assets] gameRoot=%s", PathToUtf8(impl_->gameRoot).c_str());

    std::string text;
    IniDoc faData;
    if (ReadAnsiTextFile(impl_->exeDir + L"\\FAData.ini", text))
    {
        faData.Parse(text);
        ApplyIniIncludes(faData, "Include", [&](const std::string& file, std::string& contents) {
            return ReadAnsiTextFile(impl_->exeDir + L"\\" + AnsiToWide(file), contents);
        });
    }
    if (ReadAnsiTextFile(impl_->exeDir + L"\\FinalAlert.ini", text))
    {
        IniDoc alert;
        alert.Parse(text);
        for (const char* key : {"ExtFacings", "ExtTilts", "PreciseDepthCalculation", "UseStrictNewTheater",
            "NewTheaterType", "InGameDisplay.Shadow", "InGameDisplay.Shadow.OnGround", "InGameDisplay.Deploy",
            "InGameDisplay.Water", "InGameDisplay.Bridge", "InGameDisplay.Cloakable", "InGameDisplay.Damage",
            "InGameDisplay.RemapableOverlay", "InGameDisplay.AnimAdjust", "InGameDisplay.Hover",
            "InGameDisplay.AlphaImage", "LightingPreview.MultUnitColor"})
        {
            const auto value = alert.Get("Options", key);
            if (!value.empty())
                faData.Set("ExtConfigs", key, value);
        }
    }
    impl_->editorIni = faData.Text();
    auto configValue = [](std::string_view value) {
        value = value.substr(0, value.find(';'));
        const size_t first = value.find_first_not_of(" \t");
        if (first == std::string_view::npos)
            return std::string();
        const size_t last = value.find_last_not_of(" \t");
        return std::string(value.substr(first, last - first + 1));
    };
    auto configRoot = [&](const std::string& raw) -> const std::wstring& {
        const auto value = UpperAscii(configValue(raw));
        return (value == "1" || value == "YES" || value == "TRUE") ? impl_->exeDir : impl_->gameRoot;
    };
    const auto flag = [&](const char* key) {
        const auto value = UpperAscii(configValue(faData.Get("ExtConfigs", key)));
        return value == "YES" || value == "TRUE" || value == "1";
    };
    impl_->allowIniIncludes = flag("AllowIncludes");
    impl_->aresIncludes = flag("IncludeType");
    for (const auto& item : faData.Items("IgnoredMixes"))
        impl_->ignoredMixes.insert(UpperAscii(configValue(item.second)));
    for (const auto& item : faData.Items("NestedMixes"))
        impl_->nestedMixes[UpperAscii(BaseName(configValue(item.second)))].push_back(item.first);
    for (const auto& item : faData.Items("ExtraDirectories"))
    {
        const auto& root = configRoot(item.second);
        const auto path = root + L"\\" + AnsiToWide(item.first);
        impl_->extraDirectories.push_back(path);
        if (&root == &impl_->exeDir)
            impl_->editorDirectories.push_back(path);
    }
    for (const auto& item : faData.Items("ExtraMixes"))
    {
        const auto& root = configRoot(item.second);
        impl_->AddRegisteredMix(root + L"\\" + AnsiToWide(item.first), item.first, item.first,
                                &root == &impl_->exeDir);
    }

    // CLoadingExt::InitMixFilesFix order for the extended MIX loader.
    if (!impl_->ignoredMixes.count("FA2EXTRA.MIX"))
        impl_->AddRegisteredMix(impl_->exeDir + L"\\fa2extra.mix", "fa2extra.mix", "editor/fa2extra.mix", true);
    const std::string mixExtension = configValue(faData.Get("Filenames", "MixExtension", "MD"));
    for (int i = 99; i >= 0; --i)
    {
        char number[3];
        sprintf_s(number, "%02d", i);
        impl_->AddByName("EXPAND" + mixExtension + number + ".MIX");
    }
    impl_->AddByName("RA2MD.MIX");
    impl_->AddByName("RA2.MIX");
    impl_->AddByName("CACHEMD.MIX");
    impl_->AddByName("CACHE.MIX");
    impl_->AddByName("LOCALMD.MIX");
    impl_->AddByName("LOCAL.MIX");
    impl_->AddGlob(impl_->gameRoot + L"\\ECACHE*.MIX");
    impl_->AddGlob(impl_->gameRoot + L"\\ELOCAL*.MIX");
    impl_->AddByName("CONQMD.MIX");
    impl_->AddByName("GENERMD.MIX");
    impl_->AddByName("GENERIC.MIX");
    impl_->AddByName("ISOGENMD.MIX");
    impl_->AddByName("ISOGEN.MIX");
    impl_->AddByName("CONQUER.MIX");
    if (!impl_->ignoredMixes.count("MARBLE.MIX") &&
        !impl_->AddRegisteredMix(impl_->exeDir + L"\\MARBLE.MIX", "MARBLE.MIX", "editor/marble.mix", true))
        impl_->AddByName("MARBLE.MIX");
    static const char* kTheaterMix[] = {
        "TEMPERATMD.MIX", "ISOTEMMD.MIX", "TEMPERAT.MIX", "ISOTEMP.MIX", "TEM.MIX",
        "SNOWMD.MIX", "ISOSNOMD.MIX", "SNOW.MIX", "ISOSNOW.MIX", "ISOSNO.MIX", "SNO.MIX",
        "URBANMD.MIX", "ISOURBMD.MIX", "URBAN.MIX", "ISOURB.MIX", "URB.MIX",
        "DESERT.MIX", "ISODES.MIX", "ISODESMD.MIX", "DES.MIX", "DESERTMD.MIX",
        "URBANNMD.MIX", "ISOUBNMD.MIX", "URBANN.MIX", "ISOUBN.MIX", "UBN.MIX",
        "LUNARMD.MIX", "ISOLUNMD.MIX", "LUNAR.MIX", "ISOLUN.MIX", "LUN.MIX",
    };
    for (const char* name : kTheaterMix)
        impl_->AddByName(name);
    impl_->AddByName("LANGMD.MIX");
    impl_->AddByName("AUDIOMD.MIX");
    impl_->AddByName("LANGUAGE.MIX");
    impl_->AddByName("AUDIO.MIX");
    impl_->AddByName("THEME" + mixExtension + ".MIX");

    if (impl_->archives.empty())
    {
        if (error)
            *error = "no MIX archive could be opened (game root: " + PathToUtf8(impl_->gameRoot) + ")";
        return false;
    }
    DebugLog("[assets] archives=%u indexed ids=%u", static_cast<unsigned>(impl_->archives.size()),
             static_cast<unsigned>(impl_->index.size()));
    for (size_t i = 0; i < impl_->archives.size(); ++i)
    {
        const Archive& archive = *impl_->archives[i];
        DebugLog("[assets] %02u %-44s entries=%5u header=%d flags=0x%08X", static_cast<unsigned>(i + 1),
                 archive.label.c_str(), static_cast<unsigned>(archive.entries.size()),
                 static_cast<int>(archive.header), archive.flags);
    }
    return true;
}

bool AssetLayer::ReadFile(std::string_view name, std::vector<uint8_t>& out, AssetSource source)
{
    out.clear();
    const std::string text(name);
    if (text.empty())
        return false;

    const std::wstring leaf = Widen(text);
    if (source == AssetSource::Editor)
    {
        if (ReadWholeLooseFile(impl_->exeDir + L"\\" + leaf, out))
            return true;
        for (const auto& dir : impl_->editorDirectories)
            if (ReadWholeLooseFile(dir + L"\\" + leaf, out))
                return true;
    }
    else
    {
        for (const auto& dir : impl_->extraDirectories)
            if (ReadWholeLooseFile(dir + L"\\" + leaf, out))
                return true;
        if (ReadWholeLooseFile(impl_->gameRoot + L"\\" + leaf, out))
            return true;
    }
    const std::string base = BaseName(text);
    if (!base.empty())
    {
        const FindLocation found = impl_->LocateId(MixNameId(base), source);
        if (found.archive < impl_->archives.size())
        {
            Archive& archive = *impl_->archives[found.archive];
            if (found.entry < archive.entries.size() && impl_->ReadRange(archive, archive.entries[found.entry], out))
                return true;
        }
    }
    missing_.push_back(base.empty() ? text : base);
    lastError_ = "asset not found: " + text;
    return false;
}

bool AssetLayer::ReadIni(std::string_view name, std::string& out, bool applyExtra)
{
    std::vector<uint8_t> raw;
    if (!ReadFile(name, raw))
        return false;
    std::string text(raw.begin(), raw.end());
    if (!applyExtra && !impl_->allowIniIncludes)
    {
        out = std::move(text);
        return true;
    }

    const std::string base = BaseName(name);
    // Report the resolved base and the overlay separately: the byte count used
    // to be the overlay's, which made precedence impossible to audit.
    const std::string source = Locate(name).source;
    DebugLog("[assets] ini %s (%u bytes) from %s", base.c_str(), static_cast<unsigned>(raw.size()),
             source.c_str());
    IniDoc document;
    document.Parse(text);
    const auto includes = [&](IniDoc& ini) {
        if (impl_->allowIniIncludes)
            ApplyIniIncludes(ini, impl_->aresIncludes ? "$Include" : "#include",
                [&](const std::string& file, std::string& contents) {
                    std::vector<uint8_t> bytes;
                    if (!ReadFile(file, bytes))
                        return false;
                    contents.assign(bytes.begin(), bytes.end());
                    return true;
                });
    };
    includes(document);
    std::vector<uint8_t> extraRaw;
    bool hasOverlay = false;
    std::string overlaySource;
    if (applyExtra && IsFa2ExtraTarget(base) && ReadFile("fa2extra_" + base, extraRaw, AssetSource::Editor))
    {
        IniDoc extra;
        extra.Parse(std::string(extraRaw.begin(), extraRaw.end()));
        includes(extra);
        document.MergeOver(extra);
        hasOverlay = true;
        overlaySource = Locate("fa2extra_" + base).source;
    }
    if (applyExtra && IsTheaterIniName(base))
        document.ApplyNewMarbleMadness();
    out = document.Text();
    if (hasOverlay)
        DebugLog("[assets] ini %s overlay fa2extra_%s (%u bytes) from %s -> merged %u bytes", base.c_str(),
                 base.c_str(), static_cast<unsigned>(extraRaw.size()), overlaySource.c_str(),
                 static_cast<unsigned>(out.size()));
    return true;
}

const Palette* AssetLayer::LoadPalette(std::string_view name, AssetSource source)
{
    const std::string key = (source == AssetSource::Editor ? "editor/" : "") + UpperAscii(name);
    const auto it = impl_->palettes.find(key);
    if (it != impl_->palettes.end())
        return it->second.get();

    std::vector<uint8_t> raw;
    if (!ReadFile(name, raw, source) || raw.size() < 768)
    {
        lastError_ = "palette not found or truncated: " + std::string(name);
        return nullptr;
    }

    auto palette = std::make_unique<Palette>();
    for (int i = 0; i < 256; ++i)
    {
        // .pal stores 6-bit R,G,B; the editor expands with <<2 (18 -> 24 bpp).
        const uint8_t r = raw[static_cast<size_t>(i) * 3 + 0];
        const uint8_t g = raw[static_cast<size_t>(i) * 3 + 1];
        const uint8_t b = raw[static_cast<size_t>(i) * 3 + 2];
        palette->Data[i].R = static_cast<uint8_t>(std::min<int>(255, r << 2));
        palette->Data[i].G = static_cast<uint8_t>(std::min<int>(255, g << 2));
        palette->Data[i].B = static_cast<uint8_t>(std::min<int>(255, b << 2));
        palette->Data[i].Zero = 0;
    }
    const Palette* result = palette.get();
    impl_->palettes.emplace(key, std::move(palette));
    return result;
}

bool AssetLayer::LoadTmp(std::string_view name, std::vector<TileBlock>& outBlocks, std::string* error)
{
    int blocksX = 0;
    int blocksY = 0;
    return LoadTmp(name, outBlocks, &blocksX, &blocksY, error);
}

bool AssetLayer::LoadTmp(std::string_view name, std::vector<TileBlock>& outBlocks, int* blocksX, int* blocksY,
                         std::string* error, AssetSource source)
{
    outBlocks.clear();
    if (blocksX)
        *blocksX = 0;
    if (blocksY)
        *blocksY = 0;

    std::vector<uint8_t> data;
    if (!ReadFile(name, data, source))
    {
        if (error)
            *error = "TMP not found: " + std::string(name);
        return false;
    }
    if (data.size() < 16)
    {
        if (error)
            *error = "TMP header truncated: " + std::string(name);
        return false;
    }

    const int32_t cblocksX = S32(&data[0]);
    const int32_t cblocksY = S32(&data[4]);
    const int32_t blockWidth = S32(&data[8]);
    const int32_t blockHeight = S32(&data[12]);
    if (cblocksX <= 0 || cblocksY <= 0 || blockWidth <= 0 || blockHeight <= 0 ||
        static_cast<int64_t>(cblocksX) * cblocksY > 1024 || blockWidth > 512 || blockHeight > 512)
    {
        if (error)
            *error = "TMP header implausible: " + std::string(name);
        return false;
    }
    const size_t blockCount = static_cast<size_t>(cblocksX) * static_cast<size_t>(cblocksY);
    if (16 + blockCount * 4 > data.size())
    {
        if (error)
            *error = "TMP offset table truncated: " + std::string(name);
        return false;
    }

    if (blocksX)
        *blocksX = cblocksX;
    if (blocksY)
        *blocksY = cblocksY;

    outBlocks.resize(blockCount);
    const size_t diamondBytes = static_cast<size_t>(blockWidth) * static_cast<size_t>(blockHeight) / 2;

    for (size_t index = 0; index < blockCount; ++index)
    {
        TileBlock& block = outBlocks[index];
        const int32_t frameOffset = S32(&data[16 + index * 4]);
        if (frameOffset == 0)
            continue;
        if (frameOffset < 0 || static_cast<size_t>(frameOffset) + 52 > data.size())
            continue;

        const uint8_t* frame = data.data() + frameOffset;
        const int32_t headerX = S32(frame + 0);
        const int32_t headerY = S32(frame + 4);
        const int32_t extraOffset = S32(frame + 8);
        const int32_t extraX = S32(frame + 20);
        const int32_t extraY = S32(frame + 24);
        const int32_t extraWidth = S32(frame + 28);
        const int32_t extraHeight = S32(frame + 32);
        const uint32_t frameFlags = U32(frame + 36);
        const uint8_t zHeight = frame[40];
        const uint8_t terrainType = frame[41];
        const uint8_t rampType = frame[42];

        // The block's cell offset inside the template; the art offset is the
        // residual (see the header of this file).
        const int col = static_cast<int>(index % static_cast<size_t>(cblocksX));
        const int row = static_cast<int>(index / static_cast<size_t>(cblocksX));

        const bool hasExtra = (frameFlags & 1u) != 0 && extraWidth > 0 && extraHeight > 0 &&
                              extraWidth <= 1024 && extraHeight <= 1024;
        int addedX = 0;
        int addedY = 0;
        int canvasWidth = blockWidth;
        int canvasHeight = blockHeight;
        int extraLeft = 0;
        int extraTop = 0;
        if (hasExtra)
        {
            extraLeft = extraX - headerX;
            extraTop = extraY - headerY;
            if (extraTop < 0)
            {
                addedY = -extraTop;
                canvasHeight += addedY;
                extraTop = 0;
            }
            if (extraLeft < 0)
            {
                addedX = -extraLeft;
                canvasWidth += addedX;
                extraLeft = 0;
            }
            canvasHeight = std::max(canvasHeight, extraTop + extraHeight);
            canvasWidth = std::max(canvasWidth, extraLeft + extraWidth);
        }
        if (canvasWidth > 1024 || canvasHeight > 1024)
            continue;

        const uint8_t* diamond = frame + 52;
        if (static_cast<size_t>(diamond - data.data()) + diamondBytes > data.size())
            continue;

        auto pixels = std::make_shared<std::vector<uint8_t>>(
            static_cast<size_t>(canvasWidth) * static_cast<size_t>(canvasHeight), 0);

        // tmp_ts_draw's diamond ramp, shifted by the extra-graphics growth.
        size_t read = 0;
        for (int y = 0; y < blockHeight; ++y)
        {
            const int width = TmpRowWidth(y, blockHeight);
            if (width <= 0)
                continue;
            const int left = (blockWidth - width) / 2 + addedX;
            const int target = y + addedY;
            if (read + static_cast<size_t>(width) > diamondBytes)
                break;
            if (left >= 0 && left + width <= canvasWidth && target < canvasHeight)
                memcpy(pixels->data() + static_cast<size_t>(target) * static_cast<size_t>(canvasWidth) + left,
                       diamond + read, static_cast<size_t>(width));
            read += static_cast<size_t>(width);
        }

        if (hasExtra)
        {
            size_t extraStart = extraOffset > 0 ? static_cast<size_t>(extraOffset) : 52 + diamondBytes;
            const size_t extraBytes = static_cast<size_t>(extraWidth) * static_cast<size_t>(extraHeight);
            if (extraStart + extraBytes <= data.size() - static_cast<size_t>(frameOffset))
            {
                const uint8_t* extra = frame + extraStart;
                auto extraImage = std::make_shared<IndexedImage>();
                extraImage->fullWidth = extraWidth;
                extraImage->fullHeight = extraHeight;
                extraImage->pixels.assign(extra, extra + extraBytes);
                extraImage->Rebuild();
                block.extraImage = std::move(extraImage);
                block.extraX = extraX - headerX;
                block.extraY = extraY - headerY;
                // The DirectDraw tile block uses the composed raster and also
                // keeps the original extra raster for the separate redraw pass.
                for (int y = 0; y < extraHeight; ++y)
                {
                    const int target = y + extraTop;
                    if (target < 0 || target >= canvasHeight)
                        continue;
                    for (int x = 0; x < extraWidth; ++x)
                    {
                        const uint8_t value = extra[static_cast<size_t>(y) * static_cast<size_t>(extraWidth) + x];
                        const int targetX = x + extraLeft;
                        if (value == 0 || targetX < 0 || targetX >= canvasWidth)
                            continue;
                        (*pixels)[static_cast<size_t>(target) * static_cast<size_t>(canvasWidth) + targetX] = value;
                    }
                }
            }
        }

        block.image = pixels;
        auto ranges = std::make_shared<std::vector<ValidRange>>();
        bool opaque = false;
        ComputeRanges(*pixels, canvasWidth, canvasHeight, *ranges, opaque);
        block.ranges = ranges;
        block.hasValidImage = opaque;
        block.blockWidth = static_cast<int16_t>(canvasWidth);
        block.blockHeight = static_cast<int16_t>(canvasHeight);
        block.xMinusExX = static_cast<int16_t>(headerX - (col - row) * kTmpStepX - addedX);
        block.yMinusExY = static_cast<int16_t>(headerY - (col + row) * kTmpStepY - addedY);
        block.height = zHeight;
        block.rampType = rampType;
        block.terrainType = terrainType;
        block.terrainTypeAlt = terrainType;
        // CLoading::LoadTile's hacks: beach (0xA) draws as water, rough (0xE) as ground.
        if (terrainType == 0x0A)
            block.terrainTypeAlt = 0x09;
        else if (terrainType == 0x0E)
            block.terrainTypeAlt = 0x00;
        block.radarLeft.B = frame[45];
        block.radarLeft.G = frame[44];
        block.radarLeft.R = frame[43];
        block.radarRight.B = frame[48];
        block.radarRight.G = frame[47];
        block.radarRight.R = frame[46];
    }
    return true;
}

std::shared_ptr<IndexedImage> AssetLayer::LoadShpFrame(std::string_view name, int frame, const Palette* palette)
{
    char key[512];
    sprintf_s(key, "%.*s#%d#%p", static_cast<int>(name.size()), name.data(), frame,
              static_cast<const void*>(palette));
    const auto it = impl_->shpFrames.find(key);
    if (it != impl_->shpFrames.end())
        return it->second;

    auto image = std::make_shared<IndexedImage>();
    std::vector<uint8_t> data;
    if (!ReadFile(name, data) || data.size() < 8)
    {
        impl_->shpFrames.emplace(key, image);
        return image;
    }

    const int16_t canvasWidth = static_cast<int16_t>(U16(&data[2]));
    const int16_t canvasHeight = static_cast<int16_t>(U16(&data[4]));
    const int16_t frameCount = static_cast<int16_t>(U16(&data[6]));
    if (canvasWidth <= 0 || canvasHeight <= 0 || frame < 0 || frame >= frameCount)
    {
        impl_->shpFrames.emplace(key, image);
        return image;
    }
    const size_t headerTable = 8 + static_cast<size_t>(frame) * 24;
    if (headerTable + 24 > data.size())
    {
        impl_->shpFrames.emplace(key, image);
        return image;
    }

    const uint8_t* record = data.data() + headerTable;
    const int16_t frameX = static_cast<int16_t>(U16(record + 0));
    const int16_t frameY = static_cast<int16_t>(U16(record + 2));
    const int16_t frameWidth = static_cast<int16_t>(U16(record + 4));
    const int16_t frameHeight = static_cast<int16_t>(U16(record + 6));
    const int32_t compression = S32(record + 8);
    const uint32_t offset = U32(record + 20);
    if (frameWidth <= 0 || frameHeight <= 0 || offset >= data.size())
    {
        impl_->shpFrames.emplace(key, image);
        return image;
    }

    const size_t pixelCount = static_cast<size_t>(frameWidth) * static_cast<size_t>(frameHeight);
    std::vector<uint8_t> framePixels;
    // The field is a FLAG MASK, not an enum: CLoading hooks test `Compression & 2`
    // (FA2sp\Miscs\Hooks.ShpLoad.cpp:144-160) and only then run LCW decode3;
    // everything else is a raw Width*Height block.  Real data uses 0 and 1 for
    // raw (CONS.shp frames 3 and 7, GI.shp frames 0 and 4 are compression 1) and
    // 2 or 3 for LCW, so testing == 0 / == 3 drops every odd-numbered raw frame.
    if ((compression & 2) == 0)
    {
        if (offset + pixelCount > data.size())
        {
            impl_->shpFrames.emplace(key, image);
            return image;
        }
        framePixels.assign(data.begin() + offset, data.begin() + offset + pixelCount);
    }
    else
    {
        if (!DecodeShpLcw3(data.data() + offset, data.size() - offset, frameWidth, frameHeight, framePixels))
        {
            impl_->shpFrames.emplace(key, image);
            return image;
        }
    }

    // LoadSHPImage: paste the frame at (X,Y) into the SHP's own canvas.
    image->fullWidth = canvasWidth;
    image->fullHeight = canvasHeight;
    image->pixels.assign(static_cast<size_t>(canvasWidth) * static_cast<size_t>(canvasHeight), 0);
    for (int y = 0; y < canvasHeight; ++y)
    {
        for (int x = 0; x < canvasWidth; ++x)
        {
            const int sourceX = x - frameX;
            const int sourceY = y - frameY;
            if (sourceX < 0 || sourceY < 0 || sourceX >= frameWidth || sourceY >= frameHeight)
                continue;
            image->pixels[static_cast<size_t>(y) * static_cast<size_t>(canvasWidth) + static_cast<size_t>(x)] =
                framePixels[static_cast<size_t>(sourceY) * static_cast<size_t>(frameWidth) + static_cast<size_t>(sourceX)];
        }
    }
    image->palette = palette;
    image->clip.fullWidth = canvasWidth;
    image->clip.leftOffset = 0;
    image->frameCount = frameCount;
    image->frameIndex = static_cast<int16_t>(frame);
    image->Rebuild();

    impl_->shpFrames.emplace(key, image);
    return image;
}

int AssetLayer::ShpFrameCount(std::string_view name)
{
    std::vector<uint8_t> data;
    if (!ReadFile(name, data) || data.size() < 8)
        return 0;
    const int16_t width = static_cast<int16_t>(U16(&data[2]));
    const int16_t height = static_cast<int16_t>(U16(&data[4]));
    const int16_t count = static_cast<int16_t>(U16(&data[6]));
    if (width <= 0 || height <= 0 || count <= 0 || count > 4096)
        return 0;
    return count;
}

bool AssetLayer::IsShpFrameMarked(std::string_view name, int frame)
{
    std::vector<uint8_t> data;
    if (frame < 0 || !ReadFile(name, data) || data.size() < 8 || frame >= U16(&data[6]))
        return false;
    const size_t offset = 8 + static_cast<size_t>(frame) * 24;
    return offset + 24 <= data.size() && U32(&data[offset + 12]) != 0;
}

int AssetLayer::TmpBlockCount(std::string_view name)
{
    std::vector<uint8_t> data;
    if (!ReadFile(name, data) || data.size() < 16)
        return 0;
    const int32_t columns = S32(&data[0]);
    const int32_t rows = S32(&data[4]);
    if (columns <= 0 || rows <= 0 || columns > 64 || rows > 64)
        return 0;
    return static_cast<int>(columns * rows);
}

bool AssetLayer::HasFile(std::string_view name)
{
    std::vector<uint8_t> probe;
    const size_t missingBefore = missing_.size();
    const bool found = ReadFile(name, probe);
    if (!found && missing_.size() > missingBefore)
        missing_.pop_back();
    return found;
}

AssetLayer::FileInfo AssetLayer::Locate(std::string_view name)
{
    FileInfo info;
    const std::string text(name);
    const std::string base = BaseName(text);
    for (const auto& directory : impl_->extraDirectories)
    {
        const std::wstring candidate = directory + L"\\" + AnsiToWide(text);
        if (FileExists(candidate))
        {
            info.found = true;
            info.source = PathToUtf8(candidate);
            return info;
        }
    }
    if (FileExists(impl_->gameRoot + L"\\" + Widen(text)))
    {
        info.found = true;
        info.source = "gameRoot/" + text;
        return info;
    }
    const FindLocation found = impl_->LocateId(MixNameId(base));
    if (found.archive != 0xFFFFFFFFu && found.archive < impl_->archives.size())
    {
        const Archive& archive = *impl_->archives[found.archive];
        if (found.entry < archive.entries.size())
        {
            info.found = true;
            info.source = archive.label;
            return info;
        }
    }
    return info;
}

void AssetLayer::DumpDiagnostics(const std::wstring& path, const std::vector<std::string>& names)
{
    FILE* file = nullptr;
    if (_wfopen_s(&file, path.c_str(), L"wb") != 0 || !file)
        return;
    fprintf(file, "# MapRender asset stack (%u archives, %u ids)\n", static_cast<unsigned>(impl_->archives.size()),
            static_cast<unsigned>(impl_->index.size()));
    fprintf(file, "# exeDir=%s\n", PathToUtf8(impl_->exeDir).c_str());
    fprintf(file, "# gameRoot=%s\n", PathToUtf8(impl_->gameRoot).c_str());
    for (size_t i = 0; i < impl_->archives.size(); ++i)
    {
        const Archive& archive = *impl_->archives[i];
        fprintf(file, "ARCHIVE %02u\t%s\n", static_cast<unsigned>(i + 1), archive.label.c_str());
    }
    for (const std::string& name : names)
    {
        const FileInfo info = Locate(name);
        if (!info.found)
            fprintf(file, "MISS\t%s\n", name.c_str());
        else
            fprintf(file, "HIT\t%s\t%s\n", name.c_str(), info.source.c_str());
    }
    fclose(file);
}

const std::wstring& AssetLayer::GameRoot() const
{
    return impl_->gameRoot;
}

const std::wstring& AssetLayer::AssetRoot() const
{
    return impl_->exeDir;
}

const std::string& AssetLayer::EditorIni() const
{
    return impl_->editorIni;
}

std::string MergeRenderIni(std::string_view base, std::string_view overrides)
{
    IniDoc document;
    document.Parse(base);
    IniDoc patch;
    patch.Parse(overrides);
    document.MergeOver(patch);
    return document.Text();
}

// ===========================================================================
// Theatre naming helpers (CLoadingExt)
// ===========================================================================
const char* TheaterFileExtension(char theaterLetter)
{
    switch (theaterLetter)
    {
    case 'A':
        return ".sno";
    case 'U':
        return ".urb";
    case 'N':
        return ".ubn";
    case 'D':
        return ".des";
    case 'L':
        return ".lun";
    case 'T':
    default:
        return ".tem";
    }
}

const char* TheaterTileExtension(char theaterLetter)
{
    return TheaterFileExtension(theaterLetter);
}

char TheaterSuffixLetter(const std::string& theaterName)
{
    const std::string upper = UpperAscii(theaterName);
    if (upper == "TEMPERATE")
        return 'T';
    if (upper == "SNOW")
        return 'A';
    if (upper == "URBAN")
        return 'U';
    if (upper == "NEWURBAN")
        return 'N';
    if (upper == "LUNAR")
        return 'L';
    if (upper == "DESERT")
        return 'D';
    return 'T';
}

std::string FullPaletteName(std::string name, char theaterLetter)
{
    // CLoadingExt::GetTheaterSuffix: 3-letter theatre suffix, default TEM.
    const char* suffix = "TEM";
    switch (theaterLetter)
    {
    case 'A':
        suffix = "SNO";
        break;
    case 'U':
        suffix = "URB";
        break;
    case 'N':
        suffix = "UBN";
        break;
    case 'D':
        suffix = "DES";
        break;
    case 'L':
        suffix = "LUN";
        break;
    case 'T':
    default:
        suffix = "TEM";
        break;
    }
    if (name.size() >= 4 && EndsWithNoCase(name, ".pal"))
    {
        const std::string marker = "~~~";
        const size_t pos = name.find(marker);
        if (pos != std::string::npos)
            name.replace(pos, marker.size(), suffix);
        return name;
    }
    name += suffix;
    name += ".pal";
    return name;
}

std::string SetTheaterLetter(const std::string& id, char theaterLetter, bool generic, bool ares)
{
    std::string out = id;
    if (out.size() < 2)
        return out;
    if (generic)
    {
        out[1] = 'G';
        return out;
    }
    const char first = static_cast<char>(::toupper(static_cast<unsigned char>(out[0])));
    const char second = static_cast<char>(::toupper(static_cast<unsigned char>(out[1])) & ~0x20);
    if (ares ? std::isalpha(static_cast<unsigned char>(first)) != 0
             : first == 'G' || first == 'N' || first == 'C' || first == 'Y')
    {
        if (second == 'A' || second == 'T')
            out[1] = theaterLetter;
    }
    return out;
}

}   // namespace mrender
