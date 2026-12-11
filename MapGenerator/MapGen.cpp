#include "pch.h"
#include "MapGen.h"
#include "MapGenHillSurface.h"
#include "MapGenControls.h"
#include "MapGenTiming.h"

#include <cstring>
#include <cstdlib>
#include <cstdarg>
#include <cmath>
#include <cwchar>
#include <cstdio>
#include <numeric>
#include <set>
#include <windows.h>
#include <strsafe.h>

// ============================================================================
// Diagnostic output follows the chosen output directory, falling back to
// the executable folder before the generator has an output path.
// ============================================================================
#if RMG_DEV
void MapGenDiag::Write(const char* fmt, ...)
{
    if (!RandomMapGenerator::s_bDiagLogEnabled)
        return;

    // Take the exe folder first: the fallback used while the static directory is empty.
    wchar_t exeDir[MAX_PATH] = {};
    if (GetModuleFileNameW(nullptr, exeDir, MAX_PATH) == 0)
        return;
    wchar_t* slash = wcsrchr(exeDir, L'\\');
    if (slash == nullptr)
        return;
    slash[1] = L'\0';

    const auto& output = RandomMapGenerator::s_diagDir_;
    const std::wstring dir = output.empty() ? std::wstring(exeDir) : output;
    CreateDirectoryW(dir.c_str(), nullptr);   // already exists -> fails, ignore

    wchar_t path[MAX_PATH] = {};
    if (dir.size() >= MAX_PATH - 16)
        return;
    wcscpy_s(path, MAX_PATH, dir.c_str());
    wcscat_s(path, MAX_PATH, L"rmg_diag.log");

    static bool first = true;
    FILE* fp = nullptr;
    if (_wfopen_s(&fp, path, first ? L"w" : L"a") != 0 || fp == nullptr)
        return;
    first = false;

    char buf[600];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    fputs(buf, fp);
    fputc('\n', fp);
    fclose(fp);
}
#endif

// ============================================================================
// Size interpolation tables (players 2-8, index 0-6)
// Source: 0x7ED634 / 0x7ED650 / 0x7ED66C / 0x7ED688
// ============================================================================
static const int kWmin[7] = { 70, 70, 70, 80, 90, 100, 100 };
static const int kWmax[7] = { 80, 80, 80, 90, 100, 110, 120 };
static const int kHmin[7] = { 70, 70, 70, 80, 90, 100, 100 };
static const int kHmax[7] = { 80, 80, 80, 90, 100, 110, 120 };

static const float kSizeClamp = 1.2f;
static const float kOneThird  = 1.0f / 3.0f;

// F2I64 (Game::F2I64 0x7C5F00, truncate toward zero) moved to MapGen.h - both
// this file and MapGenRiver.cpp use it.

// ============================================================================
// R250 Random Number Generator - exact replication of dst_ (0xABE890)
// ============================================================================

// Seed mixing tables (0x839644 / 0x839690, little-endian dwords)
static const uint32_t kSeedT1[4] =
    { 0xBAA96887u, 0x1E17D32Cu, 0x03BCDC3Cu, 0x0F33D1B2u };
static const uint32_t kSeedT2[5] =
    { 0x48AAD7E4u, 0x4B0F3B58u, 0xE874F0C3u, 0x6955C5A6u, 0x55A7CA46u };

// kUnitScale (Random_w scale, dbl_7ED898) moved to MapGen.h - both this file
// and MapGenRiver.cpp use it.

R250Random::R250Random()
    : index1_(0), index2_(103), gaussHave_(false), gaussSaved_(0.0)
{
    for (int i = 0; i < 250; ++i)
        buffer_[i] = 0;
}

// ---------------------------------------------------------------------------
// Seed (sub_65C6D0)
//
// Per-slot 4-round mixing. Assembly-verified details:
//   - v3 resets to the seed constant for every slot
//   - v4 chain: v4(slot) -> v8 -> v8 -> v8, written to buffer[slot]
//   - v3 chain: seed -> slot -> v8_1 -> v8_2 (previous v4 each round)
//   - hi = v7 SAR 16 (arithmetic), lo = v7 & 0xFFFF
//   - t = lo*lo + ~(hi*hi)   (imul/mul low 32 bits are identical)
//   - rot = (t SAR 16) | (t SHL 16)  - NOT a pure rotate when t < 0
//   - v8 = v3 ^ (hi*lo + (T2[n+1] ^ rot)), T2 indexed 1..4
// ---------------------------------------------------------------------------
void R250Random::Seed(uint32_t seed)
{
    for (int slot = 0; slot < 250; ++slot)
    {
        uint32_t v3 = seed;
        uint32_t v4 = (uint32_t)slot;
        for (int n = 0; n < 4; ++n)
        {
            uint32_t prev = v4;
            uint32_t v7 = v4 ^ kSeedT1[n];
            uint32_t hi = (uint32_t)((int32_t)v7 >> 16);  // sar
            uint32_t lo = v7 & 0xFFFFu;
            uint32_t hihi = hi * hi;
            uint32_t hilo = hi * lo;
            uint32_t lolo = lo * lo;
            uint32_t t = lolo + ~hihi;
            uint32_t rot = ((uint32_t)((int32_t)t >> 16)) | (t << 16);
            uint32_t v8 = v3 ^ (hilo + (kSeedT2[n + 1] ^ rot));
            v4 = v8;
            v3 = prev;
        }
        buffer_[slot] = v4;
    }
    index1_ = 0;    // this[1]
    index2_ = 103;  // this[2]
    // sub_598960 also resets the GaussState at 0xABDFB8 right after
    // seeding dst_: {flag byte = 0, saved = 0.0, fn = Random_w}
    gaussHave_ = false;
    gaussSaved_ = 0.0;
}

// ---------------------------------------------------------------------------
// Next (Randomizer::Random, 0x65C780)
//   buffer[index1] ^= buffer[index2]; result = buffer[index1];
//   both indices advance with wrap at 250.
//   (byte-size guard at this[0] is permanently 0 after seeding - skipped)
// ---------------------------------------------------------------------------
uint32_t R250Random::Next()
{
    buffer_[index1_] ^= buffer_[index2_];
    uint32_t result = buffer_[index1_];

    int i1 = index1_ + 1;
    int i2 = index2_ + 1;
    index1_ = i1;
    index2_ = i2;
    if (i1 >= 250)
        index1_ = 0;
    if (i2 >= 250)
        index2_ = 0;

    return result;
}

// ---------------------------------------------------------------------------
// RandomRanged (Randomizer::RandomRanged, 0x65C7E0)
//   - min == max -> min; else swap so min < max
//   - bit scan: n31 walks 30..0 (pre-decrement in asm), n31 = msb(nRange)
//   - mask = low (n31+1) bits; rejection: r = mask & Next() while r > range
//   - consumes a variable number of Next() calls
// ---------------------------------------------------------------------------
int R250Random::RandomRanged(int min, int max)
{
    if (min == max)
        return min;

    int nMin = min;
    int nMax = max;
    if (min > max)
    {
        nMin = max;
        nMax = min;
    }

    int nRange = nMax - nMin;

    int n31 = 31;
    if (nRange >= 0)
    {
        do
        {
            if (n31 <= 0)
                break;
            --n31;
        } while (((1 << n31) & nRange) == 0);
    }

    int mask = ~(-1 << (n31 + 1));
    int r = nRange + 1;
    while (r > nRange)
        r = (int)((uint32_t)mask & Next());

    return nMin + r;
}

// ---------------------------------------------------------------------------
// RandomFloatRange (sub_598030, fastcall: ecx=lo, edx=hi)
//   range = (double)(uint32)(hi - lo + 1)     [fild via zero-extended qword]
//   base  = (double)(uint32)lo
//   loop: F2I64(Next() * range * kUnitScale + base); reject if > hi (unsigned)
// ---------------------------------------------------------------------------
int R250Random::RandomFloatRange(int lo, int hi)
{
    double range = (double)(uint32_t)((uint32_t)hi - (uint32_t)lo + 1u);
    double base = (double)(uint32_t)lo;

    for (;;)
    {
        uint32_t r = Next();
        double x = (double)(uint64_t)r * range * kUnitScale + base;
        int64_t v = (int64_t)x;  // F2I64: truncate toward zero
        if ((uint32_t)v <= (uint32_t)hi)  // asm: cmp eax, esi / ja
            return (int)v;
    }
}

// ---------------------------------------------------------------------------
// Unit (Randomizer::Random_w, 0x598000)
//   fild(zero-extended Next()) then fmul dbl_7ED898
// ---------------------------------------------------------------------------
double R250Random::Unit()
{
    return (double)(uint64_t)Next() * kUnitScale;
}

// ---------------------------------------------------------------------------
// Chance25 (sub_599650 @ 0x59a4cc inline)
//   flag = Random() * kUnitScale < 0.25
//   (integer-equivalent: Next() <= 0x3FFFFFFF; no boundary ambiguity)
// ---------------------------------------------------------------------------
bool R250Random::Chance25()
{
    return Next() * kUnitScale < 0.25;
}

// ---------------------------------------------------------------------------
// Gaussian (sub_5980C0, Marsaglia polar method)
//
// Game state (GaussState at 0xABDFB8, reset in sub_598960):
//   +0x00 flag byte, +0x08 saved double, +0x10 fn ptr -> Random_w
// The uniform samples come from the SAME main RNG dst_ (via Random_w),
// each Unit() call consumes exactly one Next().
//
// asm-verified order: first call -> u, second call -> v;
// s = v*v + u*u; reject s >= 1.0, then reject s == 0.0;
// factor = sqrt((-ln(s) - ln(s)) / s); saved = factor*v, return factor*u.
// ---------------------------------------------------------------------------
double R250Random::Gaussian()
{
    if (gaussHave_)
    {
        gaussHave_ = false;
        return gaussSaved_;
    }

    double a = Unit();
    double b = Unit();
    double u = a + a - 1.0;
    double v = b + b - 1.0;
    double s = v * v + u * u;
    while (s >= 1.0 || s == 0.0)
    {
        a = Unit();
        b = Unit();
        u = a + a - 1.0;
        v = b + b - 1.0;
        s = v * v + u * u;
    }

    double lns = std::log(s);  // asm: fldln2 + fyl2x
    double factor = std::sqrt((-lns - lns) / s);

    gaussHave_ = true;
    gaussSaved_ = factor * v;
    return factor * u;
}

// ============================================================================
// RandomMapGenerator implementation
// ============================================================================

RandomMapGenerator::RandomMapGenerator()
    : iniLoaded_(false)
    , cellPool_(nullptr)
    , cellSlots_(nullptr)
    , slotRows_(0)
    , slotStride_(512)
    , cellCount_(0)
    , workCells_(nullptr)
    , random25Flag_(false)
    , baseLevel_(4)
    , usedWaterCells_(0)
    , genCode_(0)
    , waterTileIndex_(-1)
    , shoreTileIndex_(-1)
    , greenTileIndex_(-1)
    , clearToGreenLatIndex_(-1)
    , waterCliffsIndex_(-1)
    , destroyableCliffsIndex_(-1)
    , cliffRampsIndex_(-1)
    , waterCavesIndex_(-1)
    , bridgeSetIndex_(-1)
    , woodBridgeSetIndex_(-1)
    , rampBaseIndex_(-1)
    , slopeSetPiecesIndex_(-1)
    , pavedRoadsIndex_(-1)
    , pavedRoadEndsIndex_(-1)
    , miscPaveTileIndex_(-1)
    , paveTileIndex_(-1)
    , waterAmount_(0)
    , shorePieces_(-1)
    , rampSmoothIndex_(-1)
    , mmRampBaseIndex_(-1)
    , clearTileIndex_(-1)
    , roughTileIndex_(-1)
    , sandTileIndex_(-1)
    , clearToRoughLatIndex_(-1)
    , clearToSandLatIndex_(-1)
    , clearToPaveLatIndex_(-1)
    , heightBaseIndex_(-1)
    , blackTileIndex_(-1)
    , slopeSetPieces2Index_(-1)
    , monorailSlopesIndex_(-1)
    , tunnelsIndex_(-1)
    , trackTunnelsIndex_(-1)
    , dirtTunnelsIndex_(-1)
    , dirtTrackTunnelsIndex_(-1)
    , mediansIndex_(-1)
    , roughGroundIndex_(-1)
    , dirtRoadJunctionIndex_(-1)
    , dirtRoadCurveIndex_(-1)
    , dirtRoadStraightIndex_(-1)
    , pavedRoadSlopesIndex_(-1)
    , dirtRoadSlopesIndex_(-1)
    , rocksIndex_(-1)
    , waterBridgeIndex_(-1)
    , cliffBackImpassability_(-1)
    , currentBuildingType_(0)
    , regionIdCounter_(0)
{
    std::memset(&config_, 0, sizeof(config_));
    std::memset(&size_, 0, sizeof(size_));
    std::memset(shoreAnchor_, 0, sizeof(shoreAnchor_));
    // ReadINI leaves every tile-family global at -1 before filling it.
    for (int i = 0; i < 4; ++i)
        waterFamily4Base_[i] = -1;
    settings_.SetDefaults();

    // The progress ladder starts idle: no sink (Done clears it again) and the
    // slot-0 percentage at 0, the state sub_643C50(0, 0.0) leaves behind.
    progressSink_ = nullptr;
    progressContext_ = nullptr;
    progressPercent_ = 0;

    // Default output folder = the exe folder (with a trailing backslash). Unless the
    // window changes it, maps, radar frames and the diagnostic log land next to the exe.
    {
        wchar_t modPath[MAX_PATH] = {};
        if (GetModuleFileNameW(nullptr, modPath, MAX_PATH) != 0)
        {
            wchar_t* slash = wcsrchr(modPath, L'\\');
            if (slash != nullptr)
            {
                slash[1] = L'\0';
                outputDir_ = modPath;
                s_diagDir_ = outputDir_;
            }
        }
    }
}

// Definitions of the static members (declared in MapGen.h).
std::wstring RandomMapGenerator::s_diagDir_;

// [FA2sp] Diagnostic logging is OFF by default - see MapGen.h.
bool RandomMapGenerator::s_bDiagLogEnabled = false;
int RandomMapGenerator::s_connectionCheckFailures = 0;

// [FA2sp] RMGMD.INI is not read unless the standalone tool asks for it.
bool RandomMapGenerator::s_bLoadRmgmdIni = false;

// [FA2sp] Empty = look for the game INIs next to the executable.
std::wstring RandomMapGenerator::s_gameIniDir;

// Disk lookup is used by the diagnostic harness with loose INIs.
bool RandomMapGenerator::ResolveGameIni(const wchar_t* fileName, wchar_t* out,
                                        int outSize)
{
    if (out == nullptr || outSize <= 0)
        return false;

    // [FA2sp] With a host INI source there is no file to locate: hand the
    // logical name back so the read shims know which INI the caller wants.
    if (s_iniSource != nullptr)
    {
        wcsncpy_s(out, static_cast<size_t>(outSize), fileName, _TRUNCATE);
        return true;
    }

    wchar_t dir[MAX_PATH];
    if (!s_gameIniDir.empty())
    {
        wcsncpy_s(dir, MAX_PATH, s_gameIniDir.c_str(), _TRUNCATE);
    }
    else
    {
        if (GetModuleFileNameW(nullptr, dir, MAX_PATH) == 0)
            return false;
        if (wchar_t* slash = wcsrchr(dir, L'\\'))
            slash[1] = L'\0';
    }

    if (swprintf_s(out, static_cast<size_t>(outSize), L"%s%s", dir, fileName) < 0)
        return false;
    const DWORD attributes = GetFileAttributesW(out);
    if (attributes != INVALID_FILE_ATTRIBUTES && !(attributes & FILE_ATTRIBUTE_DIRECTORY))
        return true;
    out[0] = L'\0';
    return false;
}

// [FA2sp] When true, the six Load* passes are skipped and the host's tables
// (pushed through SetTileCellAttrs / SetOverlayTypes / ...) are used instead.
bool RandomMapGenerator::s_bUseHostData = false;

// [FA2sp] Non-null once the host supplies its parsed INIs.
RmIniSource* RandomMapGenerator::s_iniSource = nullptr;

// ---------------------------------------------------------------------------
// [FA2sp] INI read shims. Same argument order as the Win32 calls they replace,
// so the call sites only had to change name.
// ---------------------------------------------------------------------------
int RmReadInt(const char* section, const char* key, int fallback, const char* path)
{
    if (RandomMapGenerator::s_iniSource != nullptr)
        return RandomMapGenerator::s_iniSource->GetInt(path, section, key, fallback);
    return static_cast<int>(GetPrivateProfileIntA(section, key,
                                                  static_cast<UINT>(fallback), path));
}

unsigned int RmReadString(const char* section, const char* key, const char* fallback,
                          char* out, int outSize, const char* path)
{
    if (out == nullptr || outSize <= 0)
        return 0;
    out[0] = '\0';

    if (RandomMapGenerator::s_iniSource != nullptr)
    {
        // A null key means "list this section's key names", exactly like
        // GetPrivateProfileString.
        if (key == nullptr)
            return static_cast<unsigned int>(
                RandomMapGenerator::s_iniSource->GetKeyList(path, section, out, outSize));

        RandomMapGenerator::s_iniSource->GetString(path, section, key, out, outSize);
        return static_cast<unsigned int>(std::strlen(out));
    }
    return static_cast<unsigned int>(
        GetPrivateProfileStringA(section, key, fallback, out, outSize, path));
}

void RmReadSectionNames(std::vector<std::string>& out, const char* path)
{
    out.clear();

    if (RandomMapGenerator::s_iniSource != nullptr)
    {
        RandomMapGenerator::s_iniSource->GetSectionNames(path, out);
        return;
    }

    std::vector<char> buffer(256 * 1024, '\0');
    const DWORD len = GetPrivateProfileSectionNamesA(
        buffer.data(), static_cast<DWORD>(buffer.size()), path);
    if (len == 0)
        return;

    for (const char* name = buffer.data(); *name; name += std::strlen(name) + 1)
        out.push_back(name);
}

// Called after the window picks an output folder and before generation starts:
// normalize to an absolute path with a trailing backslash, create the folder if
void RandomMapGenerator::SetOutputDir(const std::wstring& dir)
{
    outputDir_ = dir;
    if (!outputDir_.empty())
    {
        const wchar_t last = outputDir_[outputDir_.size() - 1];
        if (last != L'\\' && last != L'/')
            outputDir_.push_back(L'\\');
        CreateDirectoryW(outputDir_.c_str(), nullptr);   // already exists -> fails, ignore
    }
    s_diagDir_ = outputDir_;
}

RandomMapGenerator::~RandomMapGenerator()
{
    ClearRegions();
    delete[] cellPool_;
    delete[] cellSlots_;
    delete[] workCells_;
}

// ---------------------------------------------------------------------------
// CalcMapSize (replicates 0x599665 - 0x599748)
//
//   i = clamp(playerCount - 2, 0, 6)
//   wFrac = hFrac = sizeSlider / 3.0
//   if LandType != Inland and != Mountainous: clamp both to 1.2
//   W = F2I64(Wmin[i]*(1-wFrac) + Wmax[i]*wFrac)   (visible size)
//   H = F2I64(Hmin[i]*(1-hFrac) + Hmax[i]*hFrac)
//   W' = W + 4, H' = H + 12  (MapRect, sub_42AC00)
//   workSide = W' + H' + 1  (dword_89C2DC)
// ---------------------------------------------------------------------------
MapSizeResult RandomMapGenerator::CalcMapSize(const MapGenConfig& cfg) const
{
    MapSizeResult result = {};

    int playerIdx = cfg.playerCount - 2;
    if (playerIdx < 0) playerIdx = 0;
    if (playerIdx > 6) playerIdx = 6;

    float wFrac = (float)cfg.sizeSlider * kOneThird;
    float hFrac = (float)cfg.sizeSlider * kOneThird;

    RmLandType lt = cfg.landType;
    if (lt != RmLandType::Inland && lt != RmLandType::Mountainous)
    {
        if (wFrac > kSizeClamp) wFrac = kSizeClamp;
        if (hFrac > kSizeClamp) hFrac = kSizeClamp;
    }

    float w = kWmin[playerIdx] * (1.0f - wFrac) + kWmax[playerIdx] * wFrac;
    float h = kHmin[playerIdx] * (1.0f - hFrac) + kHmax[playerIdx] * hFrac;

    result.width     = F2I64(w);
    result.height    = F2I64(h);
    result.mapWidth  = result.width + 4;
    result.mapHeight = result.height + 12;
    result.workSide  = result.mapWidth + result.mapHeight + 1;

    return result;
}

// ---------------------------------------------------------------------------
// InitCells (MapClass::CreateEmptyMap + cell reset 0x599e86 - 0x599eaa)
//
// Diamond existence: W' < x+y <= W'+2H' and |x-y| < W' (CellExists).
// Slot array: 512-stride rows, nullptr outside the diamond - this is the
// sentinel the CellIterator probes to terminate enumeration.
// Cell reset: SlopeIndex=0, Level=4, IsoTileTypeIndex=0, Height=0,
//             OverlayTypeIndex=-1, OverlayData=0.
// ---------------------------------------------------------------------------
void RandomMapGenerator::InitCells()
{
    terrainCaptureOrder_.clear();
    terrainCaptureLayout_ = {};
    delete[] cellPool_;
    delete[] cellSlots_;
    cellPool_ = nullptr;
    cellSlots_ = nullptr;
    slotRows_ = 0;
    cellCount_ = 0;

    // Rows must cover every coordinate CellExists() accepts, and that test
    // allows y up to W'+2H'-1 (x == 1). Sizing this at W'+H'+1 - as the retail
    // engine's fixed 512 grid made unnecessary - sent edge probes past the end
    // of the allocation, where the read returns whatever the heap holds. That
    // is the intermittent crash in the delta stage: sometimes a null, sometimes
    // a stray pointer.
    slotRows_ = size_.mapWidth + 2 * size_.mapHeight + 1;

    // Row pitch. The retail engine uses 512 unconditionally; sizing it from the
    // map lets w+h exceed 512 (the editor supports up to 2048).
    slotStride_ = slotRows_;

    cellSlots_ = new MapCell*[static_cast<size_t>(slotRows_) * slotStride_];
    std::memset(cellSlots_, 0, sizeof(MapCell*) * static_cast<size_t>(slotRows_) * slotStride_);

    // x spans [1, W'+H'-1] inside the diamond (x = 0 has no solution)
    int maxX = size_.mapWidth + size_.mapHeight - 1;

    for (int y = 0; y < slotRows_; ++y)
        for (int x = 0; x <= maxX; ++x)
            if (CellExists(x, y))
                ++cellCount_;

    cellPool_ = new MapCell[cellCount_];

    int idx = 0;
    for (int y = 0; y < slotRows_; ++y)
    {
        for (int x = 0; x <= maxX; ++x)
        {
            if (!CellExists(x, y))
                continue;
            MapCell& cell = cellPool_[idx];
            cell.MapCoords = x | (y << 16);
            cell.Level = baseLevel_;
            cell.IsoTileTypeIndex = 0;
            cell.SlopeIndex = 0;
            cell.Height = 0;
            cell.OverlayTypeIndex = -1;
            cell.OverlayData = 0;
            cell.AltFlags = 0;
            cellSlots_[static_cast<size_t>(slotStride_) * y + x] = &cellPool_[idx];
            ++idx;
        }
    }
}

// ---------------------------------------------------------------------------
// InitWorkArray (0x59a30a - 0x59a37f)
//   80 bytes per cell, workSide * workSide cells.
//   WorkCell ctor: bytes 64..67 = -1 (data[16]), byte 74 = 1.
// ---------------------------------------------------------------------------
void RandomMapGenerator::InitWorkArray()
{
    delete[] workCells_;
    const int workCount = size_.workSide * size_.workSide;
    workCells_ = new WorkCell[workCount];

    // The two parallel cell-attribute arrays MouseClass::Instance carries
    // (indexed through sub_56D3F0 = our PassabilityIndex) share the work
    // array's shape. Vanilla allocates them together with the map; the
    // Recalculating-cell-attributes stage is the first to write them.
    //
    // The passability byte starts at OutsideMap (7), NOT 0. Every slot outside
    // the diamond keeps that value - RecalculateCellAttributes only walks the
    // diamond - and the zone rebuild of sub_56C510 relies on it: its walk starts
    // at the array's first slot and treats "byte 0 == 7" as the only stop
    // condition, so an outside slot reading 0 lets FillZoneFromRow start on the
    // array's first row and walk its north pass off the front of the buffer.
    levelAndPassability_.assign(static_cast<size_t>(workCount),
                                CellLevelPassability{
                                    static_cast<uint8_t>(PassabilityType_OutsideMap),
                                    0, 0 });
    lastRecordedZone_ = 0;
    for (int i = 0; i < 256; ++i)
        zoneConnections_[i].clear();
    passabilityCopy_.assign(static_cast<size_t>(workCount), 0);
    levelAndPassability2_.assign(static_cast<size_t>(workCount), 0);

    // The starting-point ledger. The vanilla's ScenarioClass::Waypoints is a
    // 702-entry array that the scenario load zeroes; nothing writes it before
    // the starting-point stage, so an all-zero array is the same starting state.
    waypoints_.assign(702, CellStruct{ 0, 0 });
    startingPoints_.clear();
    startingAreas_.clear();
    startAreaMask_.clear();
    startingResourceBudgets_ = {};
    wildResourceBudget_ = {};
    resourceOwners_.clear();
    resourceApproaches_.clear();
    startingPointCount_ = 0;
}

// ---------------------------------------------------------------------------
// FillWorkCoords (0x59a385 - 0x59a3dc)
//   Enumerate cells in iterator (diagonal) order, write MapCoords into
//   workArray[x + workSide * y].
// ---------------------------------------------------------------------------
void RandomMapGenerator::FillWorkCoords()
{
    if (!workCells_ || !cellSlots_)
        return;

    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* cell = it.Next())
    {
        int x = cell->MapCoords & 0xFFFF;
        int y = (uint32_t)cell->MapCoords >> 16;
        workCells_[x + size_.workSide * y].MapCoords() = cell->MapCoords;
    }
}

// ---------------------------------------------------------------------------
// GenerateMapBody - RNG-relevant core of sub_599650 / sub_598960
//
//   1. rng_.Seed(seed)         (qmemcpy(&dst_, sub_65C6D0(v39, this[29])))
//                              + GaussState reset at 0xABDFB8 (in Seed)
//   2. ReInitMapData()         (sub_5981F0, no RNG consumption)
//   3. CalcMapSize()           (0x599665 - 0x599748)
//   4. InitCells()             (CreateEmptyMap semantics)
//   5. InitWorkArray()         (0x59a30a - 0x59a37f)
//   6. FillWorkCoords()        (0x59a385 - 0x59a3dc)
//   7. random25Flag_           (0x59a4cc, exactly ONE Random() call)
//
// Verified via dst_ xrefs: no other RNG consumer runs between the seeding
// and sub_59A6C0 terrain generation.
// ---------------------------------------------------------------------------
bool RandomMapGenerator::GenerateMapBody(const MapGenConfig& cfg)
{
    connectionRefineValid_[0]=connectionRefineValid_[1]=false;
    cliffDraftMemo_.reset();
    // [terrain shaping] RMG_DIAG=1 turns the full diagnostic log on. Off by default
    // (it slows generation down and writes a big file), but when terrain misbehaves
    // that log shows exactly what happened in each stage: SPEC / RIVER-TRY /
#if RMG_DEV
    {
        char flag[8] = {};
        if (::GetEnvironmentVariableA("RMG_DIAG", flag, sizeof(flag)) > 0
            && flag[0] != '0')
            s_bDiagLogEnabled = true;
    }
#endif

    DiagLog("==== MAP BODY START ====");
    config_ = cfg;
    startingDistribution_ = MapGenControls::StartDistribution::Random;
    startingLayoutTargets_.clear();
    startingTeams_.clear();
    config_.connectivity = (std::max)(0,(std::min)(100,cfg.connectivity));
    config_.slopeDensity = MapGenControls::Percent(cfg.slopeDensity);
    config_.surfaceDensity = MapGenControls::Percent(cfg.surfaceDensity);
    config_.wetness = MapGenControls::Percent(cfg.wetness);
    config_.terrainWavePercent = MapGenControls::Percent(cfg.terrainWavePercent);
    if(config_.effectiveVegetation>=0)config_.effectiveVegetation=(std::min)(100.0,config_.effectiveVegetation);
    globalOptions_ = cfg.global;
    terrainAudit_ = TerrainAuditStats{};
    // These outputs can refer to asset metadata reloaded by this request.
    terrainObjects_.clear();
    structures_.clear();
    currentBuildingType_ = 0;
    radarImage_ = {};
    ClearRegions();
    genCode_ = 0;
    generatedBasins_ = generatedNetworks_ = 0;
    plannedCliffExits_.clear();
    shorePieceFails_ = 0;
    cliffPieceFail_ = 0;
    cliffFallbackUsed_ = 0;
    seamFixes_ = 0;
    cliffStamps_.clear();
    placedRamps_.clear();
    rampBoundaryLevels_.clear();
    rampBoundaryContours_.reset();
    rampTransactions_.clear();beforeCliffs_.clear();beforeCliffDecor_.clear();
    treeShoreDistance_.clear();
    hillFlatLevels_.clear();
    startHillFlats_.clear();
    waterfallApron_.clear();
    riverCourses_.clear();
    tributaryCourses_.clear();
    riverOpenWater_.clear();
    riverFallWitness_ = {};
    woodBridgeLandings_.clear();
    waterSourceCodes_.clear();
    sourceIslandLabels_.clear();
    sourceIslandSizes_.clear();
    primaryIslandFootprint_ = {};
    primaryIslandSeeds_.clear();
    primaryIslandIds_.clear();
    teamIslandPlayers_.clear();
    islandTeamMasks_.clear();
    requiredIslandBridges_ = {};
    islandBridgeReservations_.clear();
    draftingPrimaryIsland_ = 0;
    primaryIslandRelief_.clear();
    primaryIslandReliefCells_.clear();
    primaryIslandCornerTreads_.clear();
    islandSeaLanes_.clear();
    plateauSeaPassages_.clear();
    plannedIslandBayWater_.clear();
    plannedIslandBayBanks_.clear();
    lakeSourceCodes_.clear();
    seaWaterCode_ = -1;
    plateauWaterContactCells_.clear();
    ordinaryFusionShoulders_.clear();
    ordinaryPlateauCells_.clear();
    plateauWaterContacts_.clear();
    protectedLandRouteCells_.clear();
    plateauWaterContactsAssembled_ = false;
    plateauWaterContactAnchorsFixed_ = false;
    beforeRegions_ = {};
    regionStageAttempt_ = 0;
    fixedWaterReservationRejected_ = false;
    dryCliffProfile_ = DryCliffProfile::Ridge;
    triedDryCliffRidge_ = false;
    hillSurfaceMetadata_.reset();surfaceTerrainMetadata_.reset();hillSurfaceMetadataHash_=0;
    placedBridges_.clear();
    scenicHighwayDecks_.clear();
    elevatedHighwayGuides_.clear();
    highwayAnchorsBeforeCliffs_ = false;
    highwayTerrainReservation_.clear();
    frozenHighwayPaving_.clear();
    frozenTerrainReservations_.reset();
    protectPavedHighwayShoulders_ = false;
    naturalShoreCodes_.clear();
    shoreContourBand_.clear();
    shoreStyleCells_.clear();
    earlyContourPatches_.clear();
    riverShoreStyle_.clear();
    riverChannelMask_.clear();
    dirtRoadsCreated_=false;
    requiredRamp_ = false;
    cliffGroundLevels_.clear();
    decorativeTerrain_.clear();
    plateauPondWater_.clear();
    plannedPlateauBasinEdits_.clear();
    offshoreIslandFloors_.clear();
    playableLakeIslands_.clear();
    broadLake_ = false;
    decorativeHighlands_ = decorativePits_ = decorativeIslands_ = 0;
    decorativePitOutlines_.clear();

    // Water amount (this[19]): rolled by the caller, same as vanilla rolls
    // it in the dialog layer (sub_597260) before generation starts.
    waterAmount_ = cfg.waterAmount;
    plannedRiverPaths_ = plannedLakes_ = 0;

    // The map's own Randomizer is seeded with the CONSTANT 0 in the vanilla
    // (0x58b770: `push 0; mov ecx, offset dword_ABE890; call sub_65C6D0`).
    // The UI seed box keeps that default (mapRngSeed == 0); a non-zero value is
    // a debug override that re-sequences the whole terrain body.
    (void)cfg.randomSeed;
    rng_.Seed(cfg.mapRngSeed);

    ReInitMapData();

    if (cfg.overrideMapWidth > 0 && cfg.overrideMapHeight > 0)
    {
        size_ = MapSizeResult::FromExtent(cfg.overrideMapWidth, cfg.overrideMapHeight);
    }
    else
    {
        size_ = CalcMapSize(cfg);
    }
    if (size_.width <= 0 || size_.height <= 0)
        return false;

    baseLevel_ = 4;
    usedWaterCells_ = 0;    // RMG this[193]: per-map river/lake budget counter

    // Theater tile families always come from TEMPERATMD.INI / SNOWMD.INI - the
    // values must match what FA2 loaded, and the file ships loose in the game
    // folder (s_gameIniDir points there under the editor).
    LoadTheaterTiles(cfg.theater);   // IsometricTileTypeClass::ReadINI [General]

    // [FA2sp] The TMP cell attributes are the only table that cannot come from
    // an INI: the host extracts each TMP out of the game MIX and pushes the
    // parsed vectors through SetTileCellAttrs(). Everything else below still
    // reads the game folder through ResolveGameIni().
    if (!s_bUseHostData)
    {
        // The data the "Recalculating cell attributes" stage reads.
        // LoadTileCellAttrs needs the tile ranges LoadTheaterTiles just
        // produced; the other four come from the rules INI.
        LoadTileCellAttrs(cfg.theater);
    }

    LoadOverlayTypes();              // OverlayTypeClass::LoadFromINI
    LoadGroundTypes();               // GroundType::Array
    LoadTiberiums();                 // TiberiumClass::LoadFromINI
    LoadNeutralTechBuildings();      // RulesClass::NeutralTechBuildings + art
    LoadMultiplayerHouses();         // rules [Countries] for the .yrm [Houses]

    InitCells();
    InitWorkArray();
    FillWorkCoords();

    random25Flag_ = rng_.Chance25();

    return true;
}

// ---------------------------------------------------------------------------
// GenerateTerrain - sub_59A6C0 segments 1 + 2
//
// Segment 1 (0x59a724 - 0x59a738): flood every diamond cell with water.
//   sub_578350(&MouseClass::Instance);            // reset iterator
//   for ( i = CellIteratorNext(); i; i = CellIteratorNext() )
//     i->IsoTileTypeIndex = nIdx;                 // WaterSet base tile
//
// Segment 2 (0x59a6f6 - 0x59a718): dispatch by this[15] (LandType):
//   0 -> sub_59AD10 (Archipelago)
//   1 -> sub_59AFA0 (Continent)
//   2 -> sub_59B200 (TeamContinent)
// LandType 3/4 (Inland/Mountainous) never reach sub_59A6C0 in vanilla
// (sub_598960 routes them to sub_59C580) and fall through, mirrored here.
//
// Segment 3 (0x59a722) and island river planning finish the water mask.
// PrepareInitialIslandCoast handles the first native shore draft:
//   4 (0x59a788) whole-map shore pass sub_57A0C0(0, 0);
//   5 (0x59a794) reset both work marks to -1, drop the island list;
//   6 (0x59a884) green the bare land that touches a shore tile.
// ---------------------------------------------------------------------------
void RandomMapGenerator::GenerateTerrain(std::optional<uint32_t> requestedSeed)
{
    // Segment 1: flood with water
    primaryIslandFootprint_ = {};
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* cell = it.Next()) {
        cell->IsoTileTypeIndex = WaterFillTile();
        const auto coords = static_cast<uint32_t>(cell->MapCoords);
        const MapGenConnections::XY at{static_cast<int>(coords&0xFFFF),static_cast<int>(coords>>16)};
        primaryIslandFootprint_.visibleCells += PrimaryIslandEdgeDistance(at) > 0;
    }
    const int low = primaryIslandFootprint_.MinimumCells();
    const int high = primaryIslandFootprint_.MaximumCells();
    const auto roll = CoordHash(size_.width,size_.height,requestedSeed.value_or(config_.mapRngSeed) ^ 0xB387E12u);
    primaryIslandFootprint_.targetCells = low <= high ? low + static_cast<int>(roll % (high-low+1)) : high;

    // Segment 2: land type dispatch (generator bodies pending)
    switch (config_.landType)
    {
    case RmLandType::Archipelago:
        GenerateArchipelago();
        break;
    case RmLandType::Continent:
        GenerateContinent();
        break;
    case RmLandType::TeamContinent:
        GenerateTeamContinent(requestedSeed.value_or(config_.mapRngSeed));
        break;
    default:
        break;
    }

    // Segment 3 (0x59a722 - 0x59a770): a water cell whose four orthogonal
    // neighbours all carry no real tile is a one-cell hole - make it land.
    CellIterator holeIt;
    holeIt.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* cell = holeIt.Next())
    {
        if (cell->IsoTileTypeIndex != WaterFillTile())            // 0x59a741
            continue;
        bool allPlaceholder = true;                              // 0x59a743
        for (int facing = 0; facing < 8; facing += 2)            // 0x59a745
        {
            if (!IsPlaceholderTile(GetNeighbourCell(cell, facing)))    // 0x59a751
            {
                allPlaceholder = false;
                break;
            }
        }
        if (allPlaceholder && primaryIslandFootprint_.cells < high) {
            cell->IsoTileTypeIndex = 0;                          // 0x59a768
            ++primaryIslandFootprint_.cells;
        }
    }

    // The river survey uses the dry island masks before native shores occupy the banks.
    RecordSourceIslands();
    GenerateIslandRivers();
    PlanIslandShorePassages();
    DiagLog("PRIMARY-ISLAND-FOOTPRINT cells=%d target=%d visible=%d",
        primaryIslandFootprint_.cells,primaryIslandFootprint_.targetCells,primaryIslandFootprint_.visibleCells);
}

void RandomMapGenerator::PrepareInitialIslandCoast()
{
    // Trace the settled island silhouettes after their rivers and capes.
    // The water-mask stage has already finished. The current bridge and
    // coastal relief surveys still read this native shoreline draft.
    BuildWaterShore(0, 0);
    ReserveIslandEdgeWater();
    // A new river can introduce repeats after the raw coast has been
    // planned. Give the new banks an early fitting pass before the
    // beach collar and the later terraces compete for the same ground.
    if (size_.VisibleCellCount() >= 40000
        && (config_.landType == RmLandType::Continent || config_.landType == RmLandType::TeamContinent)
        && !riverChannelMask_.empty())
        RefineConnectedTiles(true, false, 0, true, true, ShoreStyleSearch::CrowdedCoastExamples);
    // Retain sea and river provenance for the same coastal planner used on
    // inland maps. The source grid is captured before region IDs reuse it.
    seaWaterCode_ = ++genCode_;
    CellIterator water;
    water.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = water.Next()) {
        const int x = cell->MapCoords & 0xffff, y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        const int index = x + size_.workSide * y;
        WorkAt(x, y).data[14] = IsRiverFallWater(cell)
            ? (!riverChannelMask_.empty() && riverChannelMask_[index] ? seaWaterCode_ - 1 : seaWaterCode_)
            : -1;
        WorkAt(x, y).data[15] = -1;
    }

    // Segment 6 (0x59a884 - 0x59a8db): every cell carrying a shore tile that
    // still has bare neighbours stamps those neighbours with the green ground
    // tile, so the land behind the shore is not left as a placeholder.
    CellIterator greenIt;
    greenIt.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* cell = greenIt.Next())
    {
        const int tile = cell->IsoTileTypeIndex;
        if (tile < shorePieces_ || tile >= shorePieces_ + 42)    // 0x59a89b
            continue;
        for (int facing = 0; facing < 8; facing += 2)            // 0x59a8a4
        {
            MapCell* neighbour = GetNeighbourCell(cell, facing);     // 0x59a8ae
            if (IsPlaceholderTile(neighbour))                    // 0x59a8b2
                neighbour->IsoTileTypeIndex = greenTileIndex_;   // 0x59a8c0
        }
    }
    if (std::any_of(riverCourses_.begin(), riverCourses_.end(),
                    [](const RiverCourse& river) { return river.islandSource; }))
        AddRiverWaterfalls();
}

// ---------------------------------------------------------------------------
// ClearWorkOccupancy - common generator prologue
//
// Vanilla (e.g. sub_59AD10 @ 0x59ad5e, sub_59AFA0 @ 0x59b043,
// sub_59B200 @ 0x59b063):
//   sub_578350(&MouseClass::Instance);
//   for ( i = CellIteratorNext(); i; i = CellIteratorNext() )
//     *(dword_ABED10 + 20 * i->MapCoords
//       + 20 * dword_89C2DC * HIWORD(i->MapCoords) + 15) = 0;
// (dword +15 = byte 60 = work cell data[15], the occupancy mark)
// ---------------------------------------------------------------------------
void RandomMapGenerator::ClearWorkOccupancy()
{
    CellIterator it;
    it.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (MapCell* cell = it.Next())
    {
        int x = cell->MapCoords & 0xFFFF;
        int y = (uint32_t)cell->MapCoords >> 16;
        workCells_[x + size_.workSide * y].data[15] = 0;
    }
}

// The [Map] LocalSize offsets - VisibleRect.X / VisibleRect.Y - that the
// VisibleRect-derived bounds use (same pair MapGenStartpoint.cpp and
// MapGenMakingSub.cpp carry; W' / H' are size_.width / size_.height).
static const int kVisibleOffsetX = 2;
static const int kVisibleOffsetY = 5;

MapGenConnections::XY RandomMapGenerator::ProjectPrimaryIslandCell(MapGenConnections::XY at) const
{
    return {at.first-at.second+size_.mapWidth-1-2*kVisibleOffsetX,
        at.first+at.second-size_.mapWidth-1-2*kVisibleOffsetY};
}

int RandomMapGenerator::PrimaryIslandEdgeDistance(MapGenConnections::XY at) const
{
    const auto [u,v] = ProjectPrimaryIslandCell(at);
    return (std::min)({u,v,2*size_.width-u,2*size_.height-v});
}

std::vector<int> RandomMapGenerator::AllocatePrimaryIslandLand(const std::vector<int>& weights,
    const std::vector<int>& coreRoom) const
{
    const int reserved = std::accumulate(coreRoom.begin(),coreRoom.end(),0);
    const int budget = (std::min)(primaryIslandFootprint_.MaximumCells(),(std::max)(primaryIslandFootprint_.targetCells,reserved));
    const bool fitsCores = reserved <= budget;
    const int extra = fitsCores ? budget-reserved : budget;
    const auto& shares = fitsCores ? weights : coreRoom;
    const int totalWeight = std::accumulate(shares.begin(),shares.end(),0);
    std::vector<int> areas(weights.size());
    int64_t prefix = 0;
    int assigned = 0;
    for (size_t i = 0; i < areas.size(); ++i) {
        const int part = static_cast<int>((prefix+shares[i])*extra/totalWeight);
        areas[i] = (fitsCores ? coreRoom[i] : 0) + part-assigned;
        prefix += shares[i];
        assigned = part;
    }
    return areas;
}

// ---------------------------------------------------------------------------
// Land type generators - all three implemented.
// ---------------------------------------------------------------------------

// ---------------------------------------------------------------------------
// GenerateArchipelago - one source island for each configured player.
// Without starts, the same layout builds a small group of unassigned islands.
void RandomMapGenerator::GenerateArchipelago()
{
    genCode_ = 1;
    const MapRectTag visible{kVisibleOffsetX,kVisibleOffsetY,size_.width,size_.height};
    const int players = config_.playerCount;
    const int islandCount = players ? players : rng_.RandomFloatRange(3,5);
    std::vector<MapRectTag> blocks;
    DivideIslandSeedAreas(blocks,islandCount,visible);
    ClearWorkOccupancy();
    const auto clearDraft = [&] {
        if (!primaryIslandFootprint_.cells) return;
        CellIterator cells;
        cells.Reset(cellSlots_,size_.mapWidth,slotStride_);
        while (auto* cell = cells.Next()) cell->IsoTileTypeIndex = WaterFillTile();
        primaryIslandFootprint_.cells = 0;
        primaryIslandSeeds_.clear();
    };
    uint16_t pressure = 0;
    for (unsigned attempt = 0; attempt < 4 && blocks.size() == static_cast<size_t>(islandCount); ++attempt) {
        uint16_t conflict = 0;
        if (GrowArchipelagoMasses(visible,blocks,attempt,pressure,conflict)) return;
        clearDraft();
        pressure |= conflict;
        if (!pressure) break;
        // First move the affected seed centers inside the current parcels.
        // If that cannot separate them, survey a different parcel layout.
        if (attempt >= 1 && attempt < 3) {
            blocks.clear();
            DivideIslandSeedAreas(blocks,islandCount,visible);
            pressure = static_cast<uint16_t>((1u<<islandCount)-1);
        }
    }
    if (pressure) return;

    // Use the compact allocator when a very small map or a large requested
    // base cannot fit the independent cores and their sea channels.
    DiagLog("ARCHIPELAGO compact layout islands=%d start-area=%d",islandCount,config_.startingArea);
    // Visit the eight massif families in a seeded permutation. Neighbouring
    // islands can differ in shape even if their land budgets are close.
    const auto familyOrder = CoordHash(visible.Width,visible.Height,config_.mapRngSeed ^ 0x152A3u);
    int family = static_cast<int>(familyOrder % 8);
    const int familyStep = 2 * static_cast<int>((familyOrder >> 8) % 4) + 1;

    std::vector<int> weights, coreRoom;
    for (auto& rect : blocks) {
        const auto salt = CoordHash(rect.X,rect.Y,config_.mapRngSeed ^ 0x2912u);
        const int trimLimit = players >= 5 ? 2 : 5;
        const int trimX = static_cast<int>(salt%trimLimit);
        const int trimY = static_cast<int>((salt>>8)%trimLimit);
        if (rect.Width > trimX+8) {
            rect.Width -= trimX;
            rect.X += (salt&64) ? trimX : 0;
        }
        if (rect.Height > trimY+8) {
            rect.Height -= trimY;
            rect.Y += (salt&128) ? trimY : 0;
        }
        const int room = (std::max)(1,2*rect.Width*rect.Height);
        const double variation = rect.Width >= 5 && rect.Height >= 5 ? .90+.20*rng_.Unit() : 1.0;
        weights.push_back((std::max)(1,static_cast<int>(room*variation)));
        coreRoom.push_back(players ? static_cast<int>((std::min)(2LL*config_.startingArea+180,static_cast<long long>(room))) : 0);
    }
    const auto budgets = AllocatePrimaryIslandLand(weights,coreRoom);
    const int total = std::accumulate(budgets.begin(),budgets.end(),0);
    for (size_t i = 0; i < blocks.size(); ++i) {
        const auto& rect = blocks[i];
        if (rect.Width < 5 || rect.Height < 5 || !budgets[i]) continue;
        const int centreX = rect.X+rect.Width/2+rect.Height/2+rect.Y+1;
        const int centreY = rect.Y+size_.mapWidth+rect.Height/2-rect.Width/2-rect.X;
        const int packed = centreX | (centreY<<16);
        const int minimum = static_cast<int>((int64_t{primaryIslandFootprint_.MinimumCells()}*budgets[i]+total-1)/total);
        const int seed = GrowIslandMass(rect,packed,budgets[i],minimum,family);
        family = (family + familyStep) % 8;
        if (seed) primaryIslandSeeds_.emplace_back(seed&0xFFFF,static_cast<uint32_t>(seed)>>16);
    }
}

// ---------------------------------------------------------------------------
// Allocate space for the starting centers. The normal island generator
// uses these rectangles to place its seeds, then forms the coasts separately.
void RandomMapGenerator::DivideIslandSeedAreas(std::vector<MapRectTag>& blocks, int count, const MapRectTag& rect)
{
    if (count <= 0) return;
    const int minimumCore = config_.playerCount
        ? static_cast<int>(std::ceil(std::sqrt(config_.startingArea*.75))) + 8 : 16;
    int minimumSpan = minimumCore;
    const auto capacity = [&](const MapRectTag& area) {
        return (area.Width/minimumSpan)*(area.Height/minimumSpan);
    };
    while (minimumSpan > 8 && capacity(rect) < count) --minimumSpan;
    const uint32_t seed = rng_.Next();
    const bool roomy = static_cast<int64_t>(rect.Width)*rect.Height
        >= static_cast<int64_t>(count)*(minimumCore+5)*(minimumCore+5);
    const bool teamContinent = config_.landType == RmLandType::TeamContinent;
    const auto teamBlockSkew = [](const MapRectTag& block, int islands) {
        // Estimate a parcel after the remaining cuts. The team block needs
        // room across the shore as well as along it for two starting plots.
        const int across = (std::min)(block.Width, block.Height);
        const int along = (std::max)(block.Width, block.Height) / islands;
        return 120 * std::abs(along - across) / (along + across);
    };
    const auto layout = [&](const auto& self, const MapRectTag& area, int islands) -> void {
        if (islands == 1) {
            blocks.push_back({area.X+2,area.Y+2,area.Width-4,area.Height-4});
            return;
        }
        struct Cut { MapRectTag first{}, last{}; int count = 0, rank = 0; };
        Cut best;
        for (bool across : {true,false}) {
            const int length = across ? area.Width : area.Height;
            const int cross = across ? area.Height : area.Width;
            for (int offset = minimumSpan; offset <= length-minimumSpan; ++offset) {
                const MapRectTag first{area.X,area.Y,across ? offset : cross,across ? cross : offset};
                const MapRectTag last{area.X+(across ? offset : 0),area.Y+(across ? 0 : offset),
                    across ? length-offset : cross,across ? cross : length-offset};
                const int a = capacity(first), b = capacity(last);
                for (int n = (std::max)(1,islands-b); n <= (std::min)(islands-1,a); ++n) {
                    // Absolute capacity is checked above. Bias each cut
                    // independently so adjacent groups can stagger their
                    // centres without leaving a player a narrow sliver.
                    const auto salt = seed ^ (across ? 0x169Bu : 0xA901u);
                    const int bias = roomy ? length / (3*islands) : 0;
                    const int offsetShift = static_cast<int>(CoordHash(area.X+11*n,area.Y+7*islands,salt)
                        % static_cast<unsigned>(2*bias+1)) - bias;
                    const int proportional = length*n/islands;
                    const int mismatch = std::abs(offset-proportional-offsetShift);
                    const int axisPenalty = teamContinent ? teamBlockSkew(first,n) + teamBlockSkew(last,islands-n)
                        : (std::max)(0,cross-length) / 5;
                    const int jitter = CoordHash(area.X+offset,area.Y+n,salt)%21;
                    const int rank = 3*mismatch + std::abs(offset-proportional) + axisPenalty + jitter;
                    if (!best.count || rank < best.rank) best = {first,last,n,rank};
                }
            }
        }
        if (!best.count) return;
        self(self,best.first,best.count);
        self(self,best.last,islands-best.count);
    };
    layout(layout,rect,count);
}

// ---------------------------------------------------------------------------
// GenerateContinent - One main island with room for its rivers and a continuous coast.
void RandomMapGenerator::GenerateContinent()
{
    genCode_ = 1;
    ClearWorkOccupancy();

    const int64_t startCapacity = 2LL*config_.playerCount*config_.startingArea;
    const int budget = static_cast<int>((std::min)(int64_t{primaryIslandFootprint_.MaximumCells()},
        (std::max)(int64_t{primaryIslandFootprint_.targetCells},startCapacity)));
    const int centre = size_.mapHeight/2+size_.mapWidth/2;
    const int centrePacked = (centre+1) | (centre<<16);
    const MapRectTag bounds{kVisibleOffsetX+1,kVisibleOffsetY+1,size_.width-2,size_.height-2};
    const int seed = GrowIslandMass(bounds,centrePacked,budget,primaryIslandFootprint_.MinimumCells());
    if (seed) primaryIslandSeeds_.emplace_back(seed&0xFFFF, static_cast<uint32_t>(seed)>>16);
}

// ---------------------------------------------------------------------------
// GenerateTeamContinent - One primary island for each team of starts.
void RandomMapGenerator::GenerateTeamContinent(uint32_t requestedSeed)
{
    genCode_ = 1;
    const int players = config_.playerCount;
    // Hold the team sizes fixed when a terrain retry uses a different map seed.
    const bool smallerTeams = (CoordHash(players,0,requestedSeed ^ 0x7EA15A1u) & 1u) != 0;
    if (smallerTeams && players == 3) {
        teamIslandPlayers_ = {1,1,1};
    } else if (smallerTeams && players >= 5) {
        teamIslandPlayers_.assign(players/2,2);
        if (players%2) teamIslandPlayers_.push_back(1);
    } else {
        teamIslandPlayers_ = {(players+1)/2,players/2};
    }

    const size_t islandCount = teamIslandPlayers_.size();
    std::vector<int> coreRoom;
    for (const int members : teamIslandPlayers_) {
        coreRoom.push_back(static_cast<int>((std::min)(2LL*members*config_.startingArea,
            static_cast<long long>(primaryIslandFootprint_.MaximumCells()))));
    }
    const auto budgets = AllocatePrimaryIslandLand(std::vector<int>(islandCount,1),coreRoom);
    const int total = std::accumulate(budgets.begin(),budgets.end(),0);
    if (!total) return;

    ClearWorkOccupancy();
    const MapRectTag visible{kVisibleOffsetX,kVisibleOffsetY,size_.width,size_.height};
    std::vector<MapRectTag> blocks;
    TeamIslandChannel channel;
    if (islandCount == 2) {
        // The rectangles size the island profiles. The shared channel
        // supplies their actual facing edges when the land grows.
        const bool horizontal = rng_.Unit() >= .5;
        auto first = visible, last = visible;
        if (horizontal) {
            first.Height = last.Height = visible.Height/2-1;
            last.Y += visible.Height/2+1;
        } else {
            first.Width = last.Width = visible.Width/2-1;
            last.X += visible.Width/2+1;
        }
        blocks = {first,last};
        channel = PlanTeamIslandChannel(visible,horizontal);
    } else {
        DivideIslandSeedAreas(blocks,static_cast<int>(islandCount),visible);
        if (blocks.size() != islandCount) return;
    }

    const unsigned shapeRoll = CoordHash(size_.mapWidth,size_.mapHeight,config_.mapRngSeed ^ 0xB7715u);
    for (size_t i = 0; i < islandCount; ++i) {
        const auto& bounds = blocks[i];
        const int centreX = bounds.X+bounds.Height/2+bounds.Width/2+bounds.Y+1;
        const int centreY = bounds.Y+size_.mapWidth+bounds.Height/2-bounds.Width/2-bounds.X;
        const int center = centreX | (centreY<<16);
        const int family = static_cast<int>((shapeRoll+i*(1+2*((shapeRoll>>8)%4)))%8);
        const int minimum = static_cast<int>((int64_t{primaryIslandFootprint_.MinimumCells()}*budgets[i]+total-1)/total);
        const int seed = GrowIslandMass(bounds,center,budgets[i],minimum,family,
            channel.banks.empty() ? nullptr : &channel,i != 0);
        if (seed) primaryIslandSeeds_.emplace_back(seed&0xFFFF, static_cast<uint32_t>(seed)>>16);
    }
}

// ---------------------------------------------------------------------------
// Inland water volume is measured after native shore placement. Wet shore
// subframes contribute to the same budget as open water.
int RandomMapGenerator::CountInlandWetCells() const
{
    int wet = 0;
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) wet += IsRiverFallWater(cell);
    return wet;
}

void RandomMapGenerator::RecordRiverShores(InlandWaterLayout layout)
{
    // Record the river bed before standalone lakes or shoreline styling.
    riverChannelMask_.assign(static_cast<size_t>(size_.workSide) * size_.workSide, 0);
    std::set<int> outlines;
    CellIterator cells;
    cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
    while (const auto* cell = cells.Next()) {
        const int x = cell->MapCoords & 0xffff;
        const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
        bool wet = IsRiverFallWater(cell);
        if (IsShoreTile(cell)) {
            const int code = WorkAt(x, y).data[14];
            if (code > 0) outlines.insert(code);
            if (layout == InlandWaterLayout::LegacyHighWater) {
                const auto* frame = TileCellAttrAt(cell->IsoTileTypeIndex, cell->Height);
                wet = frame && frame->terrainType != 14;
            }
        }
        if (wet) riverChannelMask_[x + size_.workSide * y] = 1;
    }
    naturalShoreCodes_.insert(naturalShoreCodes_.end(), outlines.begin(), outlines.end());
}

void RandomMapGenerator::GenerateHighDensityWater(int water, bool allowWaterfalls)
{
    constexpr auto layout = InlandWaterLayout::LegacyHighWater;
    const int targetWater = static_cast<int>(cellCount_ * MapGenControls::WaterFraction(water));
    const uint32_t basinSeed = CoordHash(size_.width, size_.height, config_.mapRngSeed ^ 0x4C414B45u);
    const auto basin = basinSeed % 5;
    // Among maps large and wet enough for a broad basin, one roll selects
    // each new lake layout. Three rolls keep the original coast and rivers.
    if (water >= 75 && size_.width >= 52 && size_.height >= 58 && basin < 2
        && GenerateBroadLake(targetWater, basin == 0, basinSeed)) return;
    const int landTarget = 2 + CoordHash(config_.mapRngSeed, globalOptions_.seed04C, 0xD1A1DEu) % 3;
    const int riverQuota = landTarget - 1;
    const int reach = (size_.width + size_.height) * 2 / 3;
    const int branchBudget = static_cast<int>(targetWater * MapGenControls::RiverTributaryShare(reach) / riverQuota);
    ++genCode_;

    struct SavedCell { MapCell* cell; MapCell terrain; WorkCell work; };
    std::vector<SavedCell> checkpoint;
    checkpoint.reserve(cellCount_);
    CellIterator cells;
    int landMasses = CountLandMasses();
    for (int attempt = 0; attempt < 24 * riverQuota && plannedRiverPaths_ < riverQuota; ++attempt) {
        checkpoint.clear();
        cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
        while (auto* cell = cells.Next()) {
            const int x = cell->MapCoords & 0xffff;
            const int y = static_cast<uint32_t>(cell->MapCoords) >> 16;
            checkpoint.push_back({cell, *cell, WorkAt(x, y)});
        }
        const int oldCode = genCode_, oldUsed = usedWaterCells_, oldDatum = baseLevel_;
        RiverCourse course;
        std::vector<std::vector<MapGenConnections::XY>> branches;
        int start = 0;
        const int tributaryLimit = (std::max)(0, landTarget - landMasses - 1);
        const bool carved = GenerateRiver(&start, 0.0, &course.stations, &branches, &course.outlet,
            0, nullptr, nullptr, branchBudget, tributaryLimit);
        const int remainingLand = carved ? CountLandMasses() : landMasses;
        if (!carved || remainingLand <= landMasses || remainingLand > landTarget) {
            for (const auto& saved : checkpoint) {
                *saved.cell = saved.terrain;
                const int x = saved.cell->MapCoords & 0xffff;
                const int y = static_cast<uint32_t>(saved.cell->MapCoords) >> 16;
                WorkAt(x, y) = saved.work;
            }
            genCode_ = oldCode;
            usedWaterCells_ = oldUsed;
            baseLevel_ = oldDatum;
            continue;
        }
        ++genCode_;
        ++plannedRiverPaths_;
        landMasses = remainingLand;
        riverCourses_.push_back(std::move(course));
        for (auto& branch : branches) tributaryCourses_.push_back(std::move(branch));
        if (landMasses >= landTarget) break;
    }
    RecordRiverShores(layout);
    DiagLog("HIGH-WATER density=%d target=%d rivers=%d", water, targetWater, plannedRiverPaths_);
    if (GenerateCoastalSea(targetWater, layout)) return;

    // If the open coast cannot fit, use the same small number of lakes and
    // open-water accounting as the original high-density path.
    const auto countOpenWater = [&] {
        cells.Reset(cellSlots_, size_.mapWidth, slotStride_);
        int count = 0;
        while (const auto* cell = cells.Next()) count += IsWaterTile(cell);
        return count;
    };
    const uint32_t roll = MapGenHills::Hash(config_.mapRngSeed, globalOptions_.seed04C, 0x1A4B7u) % 100;
    const int lakeQuota = water < 80 ? 1 + (roll < 25) : 2;
    const int lakeArea = (std::max)(100, size_.width * size_.height * (80 + 7 * water) / 10000);
    const int attempts = water > 80 ? 32 : 24;
    int openWater = countOpenWater();
    for (int attempt = 0; attempt < attempts && openWater < targetWater && plannedLakes_ < lakeQuota; ++attempt) {
        usedWaterCells_ = openWater;
        const int area = (std::max)(100, (std::min)(targetWater - openWater + 80,
            lakeArea * (attempt < 16 ? 100 : 60) / 100));
        if (!GenerateLake(0, area, nullptr, 0, layout)) continue;
        lakeSourceCodes_.push_back(genCode_++);
        ++plannedLakes_;
        openWater = countOpenWater();
    }
    DiagLog("HIGH-WATER FALLBACK water=%d target=%d lakes=%d", openWater, targetWater, plannedLakes_);
    if (allowWaterfalls) AddRiverWaterfalls();
}

void RandomMapGenerator::GenerateSpecialTerrain(bool allowWaterfalls)
{
    MapGenTiming::Steps timing("inland-water");
    const int water = MapGenControls::Percent(waterAmount_);
    if (!water) return;
    if (water >= 70) {
        GenerateHighDensityWater(water, allowWaterfalls);
        timing.Mark("high-density-water");
        return;
    }

    const int target = static_cast<int>(cellCount_ * MapGenControls::WaterFraction(water) + .5);
    const int tolerance = (std::max)(18, cellCount_ / 600);
    const int shortSide = (std::min)(size_.width, size_.height);
    const int reach = (std::max)(40, (size_.width + size_.height) * 2 / 3);
    const double branchShare = MapGenControls::RiverTributaryShare(reach);
    // A roomy watershed can afford a separate lake. Hold its share of the
    // water until after the channel network has claimed its shore aprons.
    const int riverTarget = target - static_cast<int>(target * branchShare * .42);
    const int widthLimit = (std::min)({18, (std::max)(3, shortSide / 4), 3 + water / 5});
    // Each new course needs its own riverbed, shore frames, and dry banks.
    const int maxCourses = (std::max)(1, shortSide / 24);
    int wet = 0;
    ++genCode_;

    // A candidate can change the neighbouring shore while fitting its art.
    // Keep one checkpoint of the last accepted layout and reuse it on misses.
    struct WaterCheckpoint {
        std::vector<MapCell> cells;
        std::vector<WorkCell> work;
        int code, used, level, shoreFailures;
        size_t shoreCodes;
    } checkpoint;
    const auto save = [&] {
        checkpoint.cells.assign(cellPool_, cellPool_ + cellCount_);
        checkpoint.work.assign(workCells_, workCells_ + GetWorkCellCount());
        checkpoint.code = genCode_;
        checkpoint.used = usedWaterCells_;
        checkpoint.level = baseLevel_;
        checkpoint.shoreFailures = shorePieceFails_;
        checkpoint.shoreCodes = naturalShoreCodes_.size();
    };
    const auto restore = [&] {
        std::copy(checkpoint.cells.begin(), checkpoint.cells.end(), cellPool_);
        std::copy(checkpoint.work.begin(), checkpoint.work.end(), workCells_);
        genCode_ = checkpoint.code;
        usedWaterCells_ = checkpoint.used;
        baseLevel_ = checkpoint.level;
        shorePieceFails_ = checkpoint.shoreFailures;
        naturalShoreCodes_.resize(checkpoint.shoreCodes);
    };
    save();
    const bool needsCrossings = NeedsInlandConnections();
    const auto crossesWater = [&] {
        if (!needsCrossings) return true;
        // Shore pieces are already fitted. Test native bridge landings
        // while this water course can still be exchanged independently.
        const auto scene = CaptureTerrainConnections(false);
        return SelectRequiredIslandBridges(scene).connected;
    };

    int riverAttempts = 0;
    while (plannedRiverPaths_ < maxCourses && riverTarget - wet > tolerance) {
        const int remaining = riverTarget - wet;
        // Allocate width while routing the course, before placing native
        // shores. A later course takes only the remaining allowance.
        const int wholeWidth = std::clamp((remaining + reach / 2) / reach, 1, widthLimit);
        const int preferred = MapGenControls::WideRiver(wholeWidth) && !MapGenControls::NarrowRivers(water)
            ? wholeWidth - static_cast<int>(std::lround(wholeWidth * branchShare)) : wholeWidth;
        const int branchBudget = static_cast<int>(remaining * branchShare);
        const int maxRiverWet = riverTarget + tolerance;
        int widthCeiling = preferred;
        bool accepted = false;
        for (int attempt = 0; attempt < 18 && !accepted; ++attempt) {
            const int width = (std::max)(1, (std::min)(widthCeiling,
                preferred - (attempt / 6) * (std::max)(1, preferred / 4)));
            RiverCourse course;
            std::vector<std::vector<MapGenConnections::XY>> branches;
            int start = 0;
            ++riverAttempts;
            const bool surveyCrossing = plannedRiverPaths_ == 0 || NeedsInlandConnections();
            const bool carved = GenerateRiver(&start, 0.0, &course.stations, &branches, &course.outlet, width,
                surveyCrossing ? &course.bridgeReach : nullptr, nullptr, branchBudget);
            const int measured = carved ? CountInlandWetCells() : wet;
            if (measured <= wet || measured > maxRiverWet) {
                if (measured > maxRiverWet && width > 1 && !MapGenControls::NarrowRivers(water)) {
                    // Rescale wide courses after overshoots. For narrow
                    // channels, native shore thickness dominates the area,
                    // so prefer a shorter route at the planned width.
                    widthCeiling = (std::min)(width - 1, width * (maxRiverWet - wet) / (measured - wet));
                }
                restore();
                continue;
            }
            if (!crossesWater()) {
                DiagLog("WATER-BUDGET river width=%d wet=%d declined=no-connected-banks", width, measured);
                restore();
                continue;
            }
            DiagLog("WATER-BUDGET river width=%d wet=%d gain=%d target=%d", width, measured, measured - wet, riverTarget);
            wet = measured;
            ++genCode_;
            ++plannedRiverPaths_;
            riverCourses_.push_back(std::move(course));
            for (auto& branch : branches) tributaryCourses_.push_back(std::move(branch));
            accepted = true;
            save();
        }
        if (!accepted) break;
    }
    timing.Mark("rivers");

    RecordRiverShores(InlandWaterLayout::RiverBudget);
    save();
    const int riverWet = wet;
    timing.Mark("river-provenance");

    int lakeAttempts = 0, misses = 0, nextArea = 0;
    constexpr int minimumLakeArea = 76;
    while (target - wet >= minimumLakeArea && lakeAttempts < 12 && misses < 6) {
        const int remaining = target - wet;
        // The heap sizes the water core. Leave room for the wet shoreline
        // added by native tiling, then use the measured gain on an overshoot.
        const int core = remaining * 4 / 5 - static_cast<int>(std::sqrt(remaining));
        const int area = (std::max)(40, nextArea ? nextArea : core * (4 - misses / 2) / 4);
        ++lakeAttempts;
        const bool placed = GenerateLake(0, area, nullptr, lakeAttempts * 0x9E3779B9u);
        const int measured = placed ? CountInlandWetCells() : wet;
        if (measured <= wet || measured > target + tolerance || !crossesWater()) {
            DiagLog("WATER-BUDGET lake declined core=%d gain=%d remaining=%d", area, measured - wet, remaining);
            nextArea = measured > wet ? static_cast<int>(static_cast<int64_t>(area) * remaining / (measured - wet)) : 0;
            restore();
            ++misses;
            continue;
        }
        DiagLog("WATER-BUDGET lake core=%d wet=%d gain=%d target=%d", area, measured, measured - wet, target);
        wet = measured;
        lakeSourceCodes_.push_back(genCode_++);
        ++plannedLakes_;
        misses = nextArea = 0;
        save();
    }
    timing.Mark("lakes");

    // An edge basin is a large-area fallback when interior basins cannot
    // absorb the shortfall. Its planner receives this same total budget.
    if (target - wet > (std::max)(minimumLakeArea, cellCount_ / 20) && GenerateCoastalSea(target)) {
        timing.Mark("edge-basin");
        DiagLog("WATER-BUDGET density=%d target=%d wet=%d river-wet=%d rivers=%d attempts=%d lakes=%d attempts=%d",
            water, target, CountInlandWetCells(), riverWet, plannedRiverPaths_, riverAttempts, plannedLakes_, lakeAttempts);
        return;
    }
    timing.Mark("edge-basin");
    for (int pond = 0; pond < 2 && target - wet > tolerance; ++pond) {
        if (!GenerateSmallLake()) break;
        wet = CountInlandWetCells();
        lakeSourceCodes_.push_back(genCode_++);
        ++plannedLakes_;
    }
    timing.Mark("ponds");
    DiagLog("WATER-BUDGET density=%d target=%d wet=%d river-wet=%d rivers=%d attempts=%d lakes=%d attempts=%d",
        water, target, wet, riverWet, plannedRiverPaths_, riverAttempts, plannedLakes_, lakeAttempts);

    if (allowWaterfalls) AddRiverWaterfalls();
    timing.Mark("waterfalls");
}

// ---------------------------------------------------------------------------
// Tile predicates - sub_485060 / sub_486380
//
//   IsWaterTile       sub_485060: IsoTileTypeIndex in [nIdx, nIdx + 14)
//   IsPlaceholderTile sub_486380: IsoTileTypeIndex is 0 or 0xFFFF
//
// nIdx is the WaterSet base tile (game global 0xAA0738 = waterTileIndex_).
// ---------------------------------------------------------------------------
bool RandomMapGenerator::IsWaterTile(const MapCell* cell) const
{
    const int tile = cell->IsoTileTypeIndex;
    return tile >= waterTileIndex_ && tile < waterTileIndex_ + 14;
}

bool RandomMapGenerator::IsPlaceholderTile(const MapCell* cell) const
{
    const int tile = cell->IsoTileTypeIndex;
    return tile == 0 || tile == 0xFFFF;
}

// ---------------------------------------------------------------------------
// CellAt - MapClass::GetCellAt_MapCrd (0x5657AF).
//
// The slot index is X + (Y * slotStride_); out-of-range indices and null slots fall
// back to MapClass::InvalidCell with MapCoords stamped with the requested
// coords (here invalidCell_). Every in-diamond coordinate resolves to a real
// cell, so the sentinel is only ever produced for coordinates outside the
// diamond.
// ---------------------------------------------------------------------------
MapCell* RandomMapGenerator::CellAt(int x, int y)
{
    const int index = x + y * slotStride_;
    if (index >= 0 && index < slotRows_ * slotStride_ && cellSlots_[index])
        return cellSlots_[index];

    invalidCell_.MapCoords = (static_cast<int>(static_cast<int16_t>(x)) & 0xFFFF)
                           | (static_cast<int>(static_cast<int16_t>(y)) << 16);
    return &invalidCell_;
}

// ---------------------------------------------------------------------------
// RawSlot - Cells.Items[index] as read by the TileNeighbourMask scan.
//
// Unlike CellAt there is no InvalidCell fallback: an out-of-range index or a
// null slot yields nullptr, which the mask scan reads as "no neighbour".
// ---------------------------------------------------------------------------
MapCell* RandomMapGenerator::RawSlot(int index)
{
    if (index < 0 || index >= slotRows_ * slotStride_)
        return nullptr;
    return cellSlots_[index];
}

MapCell* RandomMapGenerator::SlotOrInvalid(int index)
{
    if (index < 0 || index >= slotRows_ * slotStride_)
        return &invalidCell_;
    MapCell* cell = cellSlots_[index];
    return (cell != nullptr) ? cell : &invalidCell_;
}

// ---------------------------------------------------------------------------
// GetNeighbourCell - CellClass::GetNeighbourCell (0x481810).
//
// Adds Neighbours[facing & 7] to the cell's MapCoords (16-bit adds, matching
// the vanilla CellStruct arithmetic) and looks the result up with CellAt.
//   [0] (0,-1)  [1] (1,-1)  [2] (1,0)  [3] (1,1)
//   [4] (0, 1)  [5] (-1,1)  [6] (-1,0) [7] (-1,-1)
// ---------------------------------------------------------------------------
MapCell* RandomMapGenerator::GetNeighbourCell(const MapCell* cell, int facing)
{
    static const int16_t kDirX[8] = { 0,  1,  1,  1,  0, -1, -1, -1 };
    static const int16_t kDirY[8] = {-1, -1,  0,  1,  1,  1,  0, -1 };

    const int16_t x = static_cast<int16_t>(cell->MapCoords & 0xFFFF) + kDirX[facing & 7];
    const int16_t y = static_cast<int16_t>((uint32_t)cell->MapCoords >> 16) + kDirY[facing & 7];
    return CellAt(x, y);
}

// ============================================================================
// RMGSettings implementation
// ============================================================================

// ---------------------------------------------------------------------------
// SetDefaults - vanilla RA2 YR RMGMD.INI contents
// (vanilla always ships the file; standalone build uses it as fallback)
// ---------------------------------------------------------------------------
void RMGSettings::SetDefaults()
{
    // The values the RMG instance's own constructor installs (0x59585f /
    // 0x595873), i.e. what the vanilla INI reader passes as the ReadInteger
    // default. The shipped rmgmd.ini then overwrites them with 900 / 1050.
    MinTiberium = 2500;   // RMGMinimumTiberium
    MaxTiberium = 5500;   // RMGMaximumTiberium
    MaxTrees    = 600;    // MaxTrees

    // by time of day: (morning, day, dusk, night)
    LevelLightSettings    = { 3,   3,   3,   3   };

    // by time of day: range 0 (black) to 100 (normal brightness)
    TemperateAmbientLight = { 75,  100, 75,  35  };
    SnowAmbientLight      = { 75,  100, 75,  55  };
    TemperateAmbientRed   = { 109, 108, 71,  51  };
    TemperateAmbientGreen = { 80,  94,  81,  46  };
    TemperateAmbientBlue  = { 49,  68,  119, 141 };
    SnowAmbientRed        = { 112, 99,  106, 76  };
    SnowAmbientGreen      = { 80,  104, 107, 74  };
    SnowAmbientBlue       = { 133, 107, 154, 118 };

    // by land type: (archipelago, continent, team continent, inland, mountainous)
    VegetationMinimums    = { 60,  60,  60,  60,  60  };
    VegetationMaximums    = { 100, 100, 100, 100, 100 };

    // by time of day: valid building INI names
    TemperateOrePatchLamps = { "TEMMORLAMP", "TEMDAYLAMP", "TEMDUSLAMP", "TEMNITLAMP" };
    SnowOrePatchLamps      = { "SNOMORLAMP", "SNODAYLAMP", "SNODUSLAMP", "SNONITLAMP" };
}

// Safe index helpers (empty group -> 0, out-of-range -> last element)
static int ListAt(const std::vector<int>& v, int i)
{
    if (v.empty()) return 0;
    if (i < 0) i = 0;
    if (i >= (int)v.size()) i = (int)v.size() - 1;
    return v[i];
}

int RMGSettings::LevelLight(int timeOfDay) const
{
    return ListAt(LevelLightSettings, timeOfDay);
}

int RMGSettings::AmbientLight(int theater, int timeOfDay) const
{
    const std::vector<int>& v = theater ? SnowAmbientLight : TemperateAmbientLight;
    return ListAt(v, timeOfDay);
}

int RMGSettings::VegetationMin(int landType) const
{
    return ListAt(VegetationMinimums, landType);
}

int RMGSettings::VegetationMax(int landType) const
{
    return ListAt(VegetationMaximums, landType);
}

// ============================================================================
// sub_5981F0 replication - re-initialize map data from RMGMD.INI
// ============================================================================

// ---------------------------------------------------------------------------
// ReadIntList - comma-separated int list (replicates sub_475D70)
//   - 512-byte read buffer
//   - strtok by "," then atoi per token
//   - empty token terminates the loop (vanilla: "if (!*token) break")
//   - key absent -> list stays empty (vanilla "not read" branch)
// ---------------------------------------------------------------------------
static void ReadIntList(const char* path, const char* key, std::vector<int>& out)
{
    out.clear();
    char buffer[512];
    DWORD n = RmReadString("General", key, "", buffer, 512, path);
    if (n == 0)
        return;

    char* next = nullptr;
    for (char* tok = strtok_s(buffer, ",", &next); tok; tok = strtok_s(nullptr, ",", &next))
    {
        if (!*tok)
            break;
        out.push_back(atoi(tok));
    }
}

// ---------------------------------------------------------------------------
// ReadNameList - comma-separated building name list (OrePatchLamps part of
// sub_5981F0)
//   - 128-byte read buffer (vanilla pBuffer_[128])
//   - list is cleared in both branches (read / not read)
//   - vanilla resolves each token via BuildingTypeClass::Find and skips
//     unknown names; standalone build keeps the raw names
// ---------------------------------------------------------------------------
static void ReadNameList(const char* path, const char* key, std::vector<std::string>& out)
{
    out.clear();
    char buffer[128];
    DWORD n = RmReadString("General", key, "", buffer, 128, path);
    if (n == 0)
        return;

    char* next = nullptr;
    for (char* tok = strtok_s(buffer, ",", &next); tok; tok = strtok_s(nullptr, ",", &next))
    {
        if (!*tok)
            break;
        out.push_back(tok);
    }
}

// ---------------------------------------------------------------------------
// ReInitMapData (replicates sub_5981F0, called from sub_599650 at 0x599685)
//
// Vanilla flow:
//   1. Open RMGMD.INI from the game directory (CCFileClass + CCINIClass)
//   2. Unconditionally clear the setting groups
//   3. Read [General] keys in this exact order:
//        RMGMinimumTiberium / RMGMaximumTiberium  (int, default = current value)
//        RMGLevelLightSettings, RMGVegetationMinimums, RMGVegetationMaximums,
//        TemperateAmbientLight, SnowAmbientLight, TemperateAmbientRed,
//        TemperateAmbientGreen, TemperateAmbientBlue, SnowAmbientRed,
//        SnowAmbientGreen, SnowAmbientBlue   (comma-separated int lists)
//        MaxTrees   (int, default = current value)
//        TemperateOrePatchLamps / SnowOrePatchLamps  (name lists)
//   4. Destroy the INI object and close the file
//
// Differences for the standalone build:
//   - INI parsing uses Win32 GetPrivateProfile* instead of CCINIClass
//   - Vanilla always ships RMGMD.INI next to the exe; when the file is
//     missing here the built-in vanilla defaults are kept instead
// ---------------------------------------------------------------------------
bool RandomMapGenerator::ReInitMapData()
{
    // [FA2sp] The host dialog supplies its own ore, tree and vegetation settings
    // and bypasses RMGMD.INI.
    //
    // Do NOT re-seed the defaults here: the constructor already did, and the
    // host calls SetSettings() BEFORE GenerateMapBody(), so resetting would
    // silently drop whatever the dialog collected.
    if (!s_bLoadRmgmdIni)
    {
        iniLoaded_ = false;
        return false;
    }

    // Keep the preloaded settings and any slider overrides applied by the caller.
    if (s_iniSource && iniLoaded_)
        return true;

    wchar_t wpath[MAX_PATH] = L"";
    if (!ResolveGameIni(L"RMGMD.INI", wpath, MAX_PATH))
        return false;
    char path[MAX_PATH];
    WideCharToMultiByte(CP_ACP, 0, wpath, -1, path, MAX_PATH, nullptr, nullptr);

    if (s_iniSource)
    {
        std::vector<std::string> sections;
        RmReadSectionNames(sections, path);
        if (sections.empty())
            return false;
    }

    settings_.LevelLightSettings.clear();
    settings_.TemperateAmbientLight.clear();
    settings_.SnowAmbientLight.clear();
    settings_.TemperateAmbientRed.clear();
    settings_.TemperateAmbientGreen.clear();
    settings_.TemperateAmbientBlue.clear();
    settings_.SnowAmbientRed.clear();
    settings_.SnowAmbientGreen.clear();
    settings_.SnowAmbientBlue.clear();
    settings_.VegetationMinimums.clear();
    settings_.VegetationMaximums.clear();
    settings_.TemperateOrePatchLamps.clear();
    settings_.SnowOrePatchLamps.clear();

    settings_.MinTiberium = (int)RmReadInt(
        "General", "RMGMinimumTiberium", (UINT)settings_.MinTiberium, path);
    settings_.MaxTiberium = (int)RmReadInt(
        "General", "RMGMaximumTiberium", (UINT)settings_.MaxTiberium, path);

    ReadIntList(path, "RMGLevelLightSettings",    settings_.LevelLightSettings);
    ReadIntList(path, "RMGVegetationMinimums",    settings_.VegetationMinimums);
    ReadIntList(path, "RMGVegetationMaximums",    settings_.VegetationMaximums);
    ReadIntList(path, "TemperateAmbientLight",    settings_.TemperateAmbientLight);
    ReadIntList(path, "SnowAmbientLight",         settings_.SnowAmbientLight);
    ReadIntList(path, "TemperateAmbientRed",      settings_.TemperateAmbientRed);
    ReadIntList(path, "TemperateAmbientGreen",    settings_.TemperateAmbientGreen);
    ReadIntList(path, "TemperateAmbientBlue",     settings_.TemperateAmbientBlue);
    ReadIntList(path, "SnowAmbientRed",           settings_.SnowAmbientRed);
    ReadIntList(path, "SnowAmbientGreen",         settings_.SnowAmbientGreen);
    ReadIntList(path, "SnowAmbientBlue",          settings_.SnowAmbientBlue);

    settings_.MaxTrees = (int)RmReadInt(
        "General", "MaxTrees", (UINT)settings_.MaxTrees, path);

    ReadNameList(path, "TemperateOrePatchLamps", settings_.TemperateOrePatchLamps);
    ReadNameList(path, "SnowOrePatchLamps",      settings_.SnowOrePatchLamps);

    iniLoaded_ = true;
    return true;
}
