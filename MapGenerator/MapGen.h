#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>
#include "MapGenConnectionAudit.h"
#include "MapGenControls.h"
#include "MapGenBridgeTiles.h"
#include "MapGenDiag.h"

namespace MapGenContours { class ContourPlan; }

// ============================================================================
// Shared numeric helpers (used by MapGen.cpp and MapGenRiver.cpp)
//
// F2I64 - Game::F2I64 (0x7C5F00, RC=3): truncate toward zero. The double
//   overload must not narrow through float first - river coordinates live on
//   the x87 stack and the game truncates the st0 value directly.
// kUnitScale - Random_w scale (dbl_7ED898): 2^-32 * (1 + 2^-32), bits
//   0x3DF0000000100000. NOT 1/2^32 and NOT the nearest double of 1/(2^32-1) -
//   do not "fix".
// ============================================================================
inline int F2I64(float v)  { return (int)v; }
inline int F2I64(double v) { return (int)v; }
constexpr double kUnitScale = 2.3283064370807974e-10;

// ============================================================================
// LandType - 5 terrain layouts from RA2 RMG
//   0 = Archipelago
//   1 = Continent
//   2 = Team Continent
//   3 = Inland (special, no 1.2 clamp)
//   4 = Mountainous (special, no 1.2 clamp)
// ============================================================================
enum class RmLandType : int
{
    Archipelago   = 0,
    Continent     = 1,
    TeamContinent = 2,
    Inland        = 3,
    Mountainous   = 4,
};

struct MapExportParameters
{
    uint32_t globalSeed;
    uint32_t userSeed;
    int orePercent;
    int vegetationPercent;
    bool useUserSeed;
};

constexpr bool UsesIslandWaterLayout(RmLandType land)
{
    return land == RmLandType::Archipelago || land == RmLandType::Continent || land == RmLandType::TeamContinent;
}

// ============================================================================
// Theater type
// ============================================================================
enum class TheaterType : int
{
    Temperate = 0,
    Snow      = 1,
};

// ============================================================================
// Time of day
// ============================================================================
enum class TimeOfDay : int
{
    Morning   = 0,
    Afternoon = 1,
    Dusk      = 2,
    Night     = 3,
};

// ============================================================================
// Rect (RectangleStruct)
// ============================================================================
struct MapRectTag
{
    int X;
    int Y;
    int Width;
    int Height;
};

// ============================================================================
// CellStruct - packed cell coordinate (YRpp GeneralStructures.h)
//   struct CellStruct { __int16 X; __int16 Y; };   // 4 bytes
// Also the element type of the foundation-preview lists, which are
// terminated by the sentinel (0x7FFF, 0x7FFF).
// ============================================================================
struct CellStruct
{
    int16_t X;
    int16_t Y;
};

// ============================================================================
// FoundationPreviewState - the DisplayClass foundation-preview fields
// (YRpp DisplayClass.h) that the water-smoothing passes read and write.
//
//   vanilla offset   YRpp member name                    here
//   +0x1174          CurrentFoundation_CenterCell        CenterCell
//   +0x1178          CurrentFoundation_TopLeftOffset     TopLeftOffset
//   +0x117C          CurrentFoundation_Data              Data
//
// Vanilla keeps these in the process-global MouseClass::Instance. The
// generator owns its own copy because two steps of BuildWaterShore touch it:
//   ResetPreviewState (sub_4A8BF0) clears it, and
//   SelectShoreTile    (sub_57ACF0) passes it to sub_4A91B0.
// Data points at a CellStruct list terminated by the (0x7FFF, 0x7FFF)
// sentinel; the list is limited to 120 entries (0x1E0 bytes).
// ============================================================================
struct FoundationPreviewState
{
    CellStruct  CenterCell;
    CellStruct  TopLeftOffset;
    CellStruct* Data;

    FoundationPreviewState()
        : CenterCell{0, 0}, TopLeftOffset{0, 0}, Data(nullptr)
    {}
};

// ============================================================================
// R250 Random Number Generator
//
// Exact replication of the game's global Randomizer (dst_ at 0xABE890):
//   - Seed  : sub_65C6D0 (4-round constant mixing per buffer slot)
//   - Next  : Randomizer::Random  (0x65C780, dual-pointer XOR feedback)
//   - Range : Randomizer::RandomRanged (0x65C7E0, bitmask rejection sampling)
//   - Unit  : Randomizer::Random_w (0x598000, Next() * 1/(2^32-1))
//   - Gauss : sub_5980C0 (Marsaglia polar method, second value cached)
// ============================================================================
// [FA2sp] Pluggable INI source.
//
// The retail build reads RMGMD.INI / rulesmd.ini / artmd.ini / temperatmd.ini
// from disk with GetPrivateProfile*, which cannot see the copies the editor
// already parsed out of the game MIX. When the host installs one of these,
// every INI lookup goes through it instead and no file is touched.
// ============================================================================
class RmIniSource
{
public:
    virtual ~RmIniSource() {}

    // [section] key -> int, or `fallback` when absent. `file` is the logical
    // INI the caller asked for ("rulesmd.ini" / "artmd.ini" /
    // "temperatmd.ini"): one source object serves them all, so it has to know
    // which one is meant.
    virtual int GetInt(const char* file, const char* section, const char* key,
                       int fallback) const = 0;

    // [section] key -> text. Writes an empty string when absent.
    virtual void GetString(const char* file, const char* section, const char* key,
                           char* out, int outSize) const = 0;

    // Every section name of `file`, in any order.
    virtual void GetSectionNames(const char* file,
                                 std::vector<std::string>& out) const = 0;

    // The section's key names as a NUL-separated list closed by an empty
    // string - what GetPrivateProfileString does for a null key. Returns the
    // number of bytes written, without the final terminator.
    virtual int GetKeyList(const char* file, const char* section,
                           char* out, int outSize) const = 0;

    // The host's overlay array includes entries from the active map rules.
    virtual bool GetOverlayTypeNames(std::vector<std::string>&) const { return false; }

    // Standalone generation reads TMPs from the same asset stack as the renderer.
    virtual bool ReadTileFile(const char*, std::vector<uint8_t>&) const { return false; }
};

// Free helpers so the call sites stay as terse as the Win32 ones. `path` is
// only used when no RmIniSource is installed.
int  RmReadInt(const char* section, const char* key, int fallback, const char* path);
unsigned int RmReadString(const char* section, const char* key, const char* fallback,
                          char* out, int outSize, const char* path);
void RmReadSectionNames(std::vector<std::string>& out, const char* path);

// ============================================================================
class R250Random
{
public:
    R250Random();

    // Seed the generator (exact replication of sub_65C6D0)
    void Seed(uint32_t seed);

    // Generate next 32-bit random integer (Randomizer::Random, 0x65C780)
    uint32_t Next();

    // Random integer in [min, max] (Randomizer::RandomRanged, 0x65C7E0).
    // Bitmask rejection sampling - consumes a variable number of Next() calls.
    int RandomRanged(int lo, int hi);

    // Random integer in [lo, hi] (sub_598030, float scaling + upper rejection)
    int RandomFloatRange(int lo, int hi);

    // Uniform double in [0, 1] (Randomizer::Random_w, 0x598000)
    double Unit();

    // 25% chance boolean (sub_599650: Random() * 2.328306437080797e-10 < 0.25)
    bool Chance25();

    // Normal-distributed double (sub_5980C0, Marsaglia polar method)
    double Gaussian();

private:
    uint32_t buffer_[250];
    int      index1_;
    int      index2_;
    bool     gaussHave_;    // sub_5980C0 cached flag
    double   gaussSaved_;   // sub_5980C0 cached second value
};

// MapCell::AltFlags bits - subset of YRpp AltCellFlags (GeneralDefinitions.h)
// that the generation path actually touches.
enum AltCellFlags
{
    // Set while a cell is covered by the building foundation currently being
    // previewed, cleared when the preview moves away (sub_4A95A0).
    AltCellFlags_ContainsBuilding = 0x2,
};

// ============================================================================
// MapCell - simplified CellClass (only fields used during generation)
//
// Cell reset loop of sub_599650 (0x599e86):
//   SlopeIndex = 0, Level = 4, IsoTileTypeIndex = 0, Height = 0,
//   OverlayTypeIndex = -1, OverlayData = 0
//
// AltFlags (CellClass::AltFlags) is not part of that reset loop - the game
// zeroes it when the map is created - but it is carried here because the
// foundation-preview bookkeeping (sub_4A95A0) writes it.
// ============================================================================
struct MapCell
{
    int  MapCoords;          // packed: low 16 bits = X, high 16 bits = Y
    int  Level;
    int  IsoTileTypeIndex;
    int  SlopeIndex;
    int  Height;
    int  OverlayTypeIndex;
    int  OverlayData;
    int  AltFlags;           // AltCellFlags bits (ContainsBuilding)

    // ---- fields the "Recalculating cell attributes" stage owns ----
    // Offsets below are the vanilla CellClass ones; they are kept here so the
    // stage's writes land somewhere the map already carries.
    int  LandType;           // cell +0xEC: LandType_* floor class
    int  Passability;        // cell +0x4C: PassabilityType
    int  TubeIndex;          // cell +0x116: tunnel index (-1 = none)
    int  ZAdjust;            // cell +0x11D: the render Z adjustment
    int  CellFlags;          // cell +0x140: the cell's own flags word
                             // (bit 0x20000 = the tile animation was attached)

    MapCell()
        : MapCoords(0), Level(4), IsoTileTypeIndex(0), SlopeIndex(0)
        , Height(0), OverlayTypeIndex(-1), OverlayData(0), AltFlags(0)
        , LandType(0), Passability(0), TubeIndex(-1), ZAdjust(0), CellFlags(0)
    {}
};

// ============================================================================
// WorkCell - 80-byte work array cell (global dword_ABED10)
//
// Byte-level init from sub_599650 (0x59a321 - 0x59a376):
//   bytes  0..3   = 0     (MapCoords, two zero words)
//   bytes  4..7   = 0     (uninitialized in game; zeroed here)
//   bytes  8..63  = 0
//   bytes 64..67  = -1    (int32, data[16])
//   bytes 68..73  = 0
//   byte  74      = 1     (flags byte)
//   bytes 75..79  = 0     (76..79 uninitialized in game; zeroed here)
//
// Linear index: X + workSide * Y  (global diamond coordinates)
// ============================================================================
struct WorkCell
{
    int data[20];  // 20 * 4 = 80 bytes

    WorkCell()
    {
        for (int i = 0; i < 20; ++i)
            data[i] = 0;
        data[16] = -1;
        Byte(74) = 1;
    }

    // Byte accessor for the flag bytes (e.g. +74 validity flag).
    unsigned char& Byte(int offset)
    {
        return reinterpret_cast<unsigned char*>(data)[offset];
    }
    unsigned char Byte(int offset) const
    {
        return reinterpret_cast<const unsigned char*>(data)[offset];
    }

    int& MapCoords() { return data[0]; }
    int  MapCoords() const { return data[0]; }
};

// ============================================================================
// CellIterator - exact replication of the game's diamond cell iterator
//
//   Reset       : sub_578350 (0x578350)
//   Next        : MapClass::CellIteratorNext (0x578290)
//
// State (from MouseClass/DisplayClass):
//   CellIterator_NextX / NextY : coordinates of the NEXT cell to return
//   CellIterator_CurrentY      : advance-branch calls remaining on diagonal
//   CellIterator_NextCell      : linear slot index into Cells.Items
//
// Iteration order: diagonals s = x+y in increasing order; within each
// diagonal, x increases / y decreases. The first cell returned is (1, W').
// Iteration terminates when the slot holds nullptr (outside the diamond).
// ============================================================================
class CellIterator
{
public:
    CellIterator() : slots_(nullptr), mapWidth_(0), stride_(512)
        , nextX_(0), nextY_(0), currentY_(0), slotIndex_(0) {}

    // Replicates sub_578350.
    //
    // `stride` is the row pitch of the slot array. The retail engine hard-codes
    // 512; this port sizes the array from the map (W'+H'+1) so maps wider than
    // 512 cells can be generated too.
    void Reset(MapCell* const* slots, int mapWidth, int stride = 512)
    {
        slots_ = slots;
        mapWidth_ = mapWidth;
        stride_ = stride;
        nextX_ = 1;
        nextY_ = mapWidth;
        currentY_ = mapWidth - 1;
        slotIndex_ = stride_ * mapWidth + 1;
    }

    // Replicates MapClass::CellIteratorNext; returns nullptr when done
    MapCell* Next()
    {
        int curY = currentY_;
        int oldSlot = slotIndex_;
        if (curY)
        {
            nextY_ -= 1;
            nextX_ += 1;
            currentY_ = curY - 1;
            slotIndex_ = oldSlot - (stride_ - 1);
        }
        else
        {
            int ny = nextY_;
            int nx = nextX_;
            nextX_ = ny;
            nextY_ = nx;
            if (((ny - mapWidth_ + nx - 1) & 1) != 0)
            {
                currentY_ = mapWidth_ - 1;
                nextY_ = nx + 1;
            }
            else
            {
                currentY_ = mapWidth_ - 2;
                nextX_ = ny + 1;
            }
            slotIndex_ = nextX_ + nextY_ * stride_;
        }
        return slots_[oldSlot];
    }

private:
    MapCell* const* slots_;
    int mapWidth_;
    int stride_;
    int nextX_;
    int nextY_;
    int currentY_;
    int slotIndex_;
};

// ============================================================================
// MapGenConfig - generation parameters (from UI, key RandomMapGenerator fields)
// ============================================================================
// ============================================================================
// GlobalMapOptions - the values sub_596300 (the random-map dialog's "start
// generation" handler, WM_COMMAND id 0x621) rolls BEFORE the map itself is
// seeded. They come from the engine's global Randomizer (this_pRandomizer,
// 0x886B88), whose seed is GetTickCount() - so the default behaviour differs
// every run, exactly like the retail game. Feeding the seed the game prints
// ("Seed is %08x") reproduces a specific run.
//
// The roll order (0x59678f - 0x59683c):
//
//     RandomRanged(0, 100)     -> flag010 = (result < 50) ? 1 : 0
//     RandomRanged(1, 4)       -> n3          (1..3)
//     RandomRanged(0, 3)       -> value020
//     RandomRanged(0, 3)       -> value018
//     RandomRanged(0, 3)       -> value03C (stored into 0xABE03C and 0xABE040)
//     sub_597260(n3)           -> reads the dialog's parameters, consumes RNG
//     RandomRanged(0, 0xFFFF)  -> seed04C (the map's random-seed label)
//
// The map's own RNG (dword_ABE890) is seeded with the constant 0 elsewhere
// (0x58b770), so the generation chain itself is deterministic.
// ============================================================================
struct GlobalMapOptions
{
    int flag010;     // dword_ABE010
    int n3;          // n3            - picks the MovementZone table
    int value020;    // dword_ABE020
    int value018;    // dword_ABE018
    int value03C;    // dword_ABE03C / dword_ABE040

    // ---- the sub_597260 rolls (this[..] on the instance at 0xABDFD8) ----
    //
    // NOTE: sub_597260 draws them from `this_pRandomizer` (0x886B88), which is
    // the game's SHARED randomizer - BattleClass / BulletClass::Detonate /
    // DropPodLocomotionClass::Process and twenty more engine sites use the same
    // object. Its state when the RMG dialog runs therefore depends on everything
    // the session did before, so the vanilla's values here are NOT reproducible.
    // Only the ranges matter for the port.
    //
    // Two lower bounds are not .rdata tables but .data arrays, dword_ABED40 /
    // dword_ABED18 (read at 0x5972a9 / 0x5972c6). Both are all zero in the image,
    // have no writer anywhere in the binary, and the only instructions that touch
    // them are those two reads - so the bound is 0: verified, not assumed.
    //
    // IMPORTANT: xrefs_to is NOT a valid way to decide whether one of these has a
    // writer or a consumer. Instance fields are written with register-relative
    // stores (sub_597260: "mov [edi+70h], eax" at 0x5972f6) that leave no xref,
    // and read either the same way or absolutely. An earlier pass used xrefs,
    // wrongly concluded these fields were never written, and modelled them as the
    // constant 0.
    //
    // The NAMES are the preset INI's keys: sub_597A30 loads [RandomMap]
    // WaterAmount / Ruggedness / UrbanPresence / Accessibility / RegionSize /
    // TiberiumLayout / Vegetation / NumPlayers / Resources / Width / Height / Seed
    // straight into this[19]/[17]/[24]/[27]/[28]/[22]/[23]/[20]/[16]/[25]/[26]/[29]
    // (0x597a30 - 0x597cb2).
    //
    // Which of them the generation consumes:
    //   waterAmount    - the river / lake stages                        (this[19])
    //   ruggedness     - hill height field, tiberium growth, LAT, rocks (this[17])
    //   vegetation     - the LAT stage (sub_5A38C0 / 5A3AE0 / 5A4280)   (this[23])
    //   accessibility  - the Making-regions ramp gate read at 0x5907b8  (this[27]).
    //                    Not cosmetic: the gate also guards a 1..2 draw that
    //                    consumes the map RNG, so a wrong value desynchronises
    //                    every later draw.
    //   regionSize     - the region size gate read at 0x58ed89         (this[28])
    //   tiberiumLayout - the starting-point want formula, 0x594f49      (this[22])
    //   urbanPresence  - NOT read during generation: only the dialog's own
    //                    load / clamp / show helpers touch it (sub_597A30 and
    //                    friends). The port needs nothing from it.     (this[24])
    int waterAmount;     // this[19]  WaterAmount    0x82B0A8[n3]  .. 0x82B0BC[n3]
    int ruggedness;      // this[17]  Ruggedness     0x82B10C[n3]  .. 0x82B120[n3]
    int urbanPresence;   // this[24]  UrbanPresence  0            .. 0x82B0F8[n3]
    int accessibility;   // this[27]  Accessibility  0            .. 0x82B0D0[n3]
    int regionSize;      // this[28]  RegionSize     0x82B080[n3] .. 0x82B094[n3]
    int tiberiumLayout;  // this[22]  TiberiumLayout 0 .. 100
    int vegetation;      // this[23]  Vegetation     RMGVegetationMinimums/Maximums[n3],
                         //                          clamped to 0..100, lo = min(lo, hi)
    int seed04C;         // this[29]  Seed           0 .. 0xFFFF - the map's random-seed label

    // ---- [????] 4 ??????(???) --------------------------------
    // ?????,????????(? FA2sp ????)?????;???
    // ??????????? RollGlobalOptions ????????,???
    // globalRng_,?????????????
    int cliffMassifs  = 3;    // 1..6   ????(????)????(90x90 ??)
    int cliffTerraces = 2;    // 1..3   ?????????(?????? 4)
    int coastMeander  = 60;   // 0..100 ??????(??????/??)
    int cliffDensity  = 50;   // 0..100 ????:0 = ?????(??????
                              //         ??);50 = 90x90 ??;?????
                              //         ??????????????(50=1x)?
};

// ----------------------------------------------------------------------------
// One entry of the hill stage's scratch elevation grid (game global
// dword_B0B6EC, 8 bytes per entry, built by sub_6B2A70).
//
// A cell's four tile corners are the `corner` fields of the four grid points
//     e(x, y), e(x + 1, y), e(x + 1, y + 1), e(x, y + 1)
// - the order sub_6B4240 and sub_6B3850 read them (their dword loads at +0 are
// what the "four corner values" are; the entry's size and its +4 / +5 flag
// bytes are pinned by the disassembly of all three users).
// ----------------------------------------------------------------------------
struct ElevationEntry
{
    int     corner;    // +0: the grid point's corner height, in fifteenths
    uint8_t blocked;   // +4: this point must not be levelled
    uint8_t touched;   // +5: sub_6B3E60 has written a corner here
    uint8_t pad[2];    // +6
};

struct MapGenConfig
{
    RmLandType  landType;     // this[15]
    int        theater;      // this[14]
    int        timeOfDay;    // this[18]  (0-3)
    int        sizeSlider;   // this[25] = this[26]  (0-3)
    int        playerCount;  // player starting areas, 0-8
    int        oreDensity;   // ore density index
    bool       multiplayer;  // false = single-player map (.map), true =
                             // multiplayer map (.yrm). Only the writer reads it:
                             // the two layouts differ in the file extension and
                             // in the [Header] / [Basic] / [Houses] sections,
                             // see SaveMapFile.
    int        waterAmount;  // this[19]  water amount percent (0-100).
                            // Rolled by the UI layer per generation
                            // (sub_597260 @ 0x597282, per-LandType range
                            // tables 0x82B0A8 / 0x82B0BC), like the seed.
    uint32_t   randomSeed;   // this[29]  (dialog seed field). NOT used to
                             // seed the map RNG any more - vanilla seeds that with
                             // the constant 0 (0x58b770); see GenerateMapBody.
    uint32_t   mapRngSeed;   // ???? RNG (rng_ / dword_ABE890) ????
                             // 0 = ???? 0;? 0 = UI ????????

    // The engine-global options rolled before generation starts. n3 picks the
    // MovementZone table the starting-point stage uses, so it belongs here
    // rather than being rolled inside the generator. See GlobalMapOptions.
    GlobalMapOptions global;

    // [FA2sp] Full map extent ([Map] Size). 0 = derive from sizeSlider /
    // playerCount as the retail dialog does.
    //
    // Needed because CalcMapSize is table-driven and can only produce 74..124,
    // which cannot cover an arbitrary editor selection when the generator is
    // used to paint a sub-region of an existing map.
    int overrideMapWidth = 0;   // W'
    int overrideMapHeight = 0;  // H'

    // 100 retains the established layout. Below 50, isolated major areas are allowed.
    int startingArea = MapGenControls::DefaultStartingArea;
    int connectivity = 100;
    int slopeDensity = 50;
    int roadDensity = 70;
    int highwayDensity = 0;
    int surfaceDensity = MapGenControls::DefaultSurfaceDensity;
    int wetness = MapGenControls::DefaultWetness;
    // Keep the UI/CLI percentage through planning and retries. Shared shape
    // helpers take the gain for the geometry they are drawing: a shore and
    // its adjacent cliff can use different gains within the same stage.
    int terrainWavePercent = MapGenControls::DefaultTerrainWavePercent;
    constexpr MapGenControls::WaveRange CliffWaveProfile() const { return {terrainWavePercent, .30}; }
    constexpr MapGenControls::WaveRange WaterWaveProfile() const { return {terrainWavePercent, .50}; }
    constexpr double CliffWave() const { return CliffWaveProfile().base; }
    constexpr double WaterWave() const { return WaterWaveProfile().base; }
    // Inclusive generator coordinates for an editor selection. Empty means the full map.
    std::array<int,4> editorSelection = {};
    // UI supplies the mapped floating-point percentage; legacy callers use global.vegetation.
    double effectiveVegetation = -1.0;
    bool withTechBuildings = true;
    void SetEditorControls(int slopes,int vegetation,bool technology,int roads=-1)
    {
        slopeDensity=MapGenControls::Percent(slopes);
        if(roads>=0)roadDensity=MapGenControls::Percent(roads);
        effectiveVegetation=MapGenControls::Vegetation(vegetation);
        withTechBuildings=technology;
    }
};

// ============================================================================
// MapSizeResult - computed map dimensions
//
//   width/height   : visible size W x H (LocalSize = {2, 5, W, H})
//   mapWidth       : full width W' (MapRect.Width)
//   mapHeight      : full height H' (MapRect.Height)
//   workSide       : W' + H' + 1  (dword_89C2DC, sub_42AC00)
// ============================================================================
struct MapSizeResult
{
    int width;
    int height;
    int mapWidth;
    int mapHeight;
    int workSide;

    static MapSizeResult FromExtent(int mapWidth, int mapHeight)
    {
        // Keep at least half the height visible on short maps.
        return {mapWidth - 4, mapHeight - (std::min)(12, mapHeight / 2),
                mapWidth, mapHeight, mapWidth + mapHeight + 1};
    }

    int VisibleCellCount() const
    {
        // The two parities inside the projected playable rectangle.
        return width * height + (width - 1) * (height - 1);
    }

    MapGenConnections::LocalSizeRect LocalBounds() const { return {2, 5, width, height}; }
};

// ============================================================================
// RadarImage - the product of the "RMG: Compute Radar Image" stage.
//
// Modelled on FinalAlert 2's minimap (CMapData::InitMinimap /
// GetMiniMapPos / Mini_UpdatePos), because FA2 is what the written .map gets
// opened in - see MapGenRadar.cpp for the full derivation.
//
//     width  = 2 * [Map] Width      (two radar pixels per cell)
//     height = [Map] Height
//
// The background is white, every cell paints its (tile, sub-tile) frame's TMP
// radar bytes as those two pixels, overlays and the starting points override,
// and cells FA2 has no art for stay white.
//
// pixels is 0xAARRGGBB, row-major, `width` pixels per row, TOP-DOWN - what a
// 32-bpp DIB with a negative height wants.
// ============================================================================
struct RadarImage
{
    int width;
    int height;
    std::vector<uint32_t> pixels;

    RadarImage() : width(0), height(0) {}

    bool Empty() const { return width <= 0 || height <= 0; }
};

// ============================================================================
// RMGSettings - all fields read from RMGMD.INI [General] (sub_5981F0)
// ============================================================================
struct RMGSettings
{
    int MinTiberium;   // RMGMinimumTiberium
    int MaxTiberium;   // RMGMaximumTiberium
    int MaxTrees;      // MaxTrees
    int OreValuePerUnit = 25;
    int GemValuePerUnit = 50;

    std::vector<int> LevelLightSettings;
    std::vector<int> TemperateAmbientLight;
    std::vector<int> SnowAmbientLight;
    std::vector<int> TemperateAmbientRed;
    std::vector<int> TemperateAmbientGreen;
    std::vector<int> TemperateAmbientBlue;
    std::vector<int> SnowAmbientRed;
    std::vector<int> SnowAmbientGreen;
    std::vector<int> SnowAmbientBlue;
    std::vector<int> VegetationMinimums;
    std::vector<int> VegetationMaximums;

    std::vector<std::string> TemperateOrePatchLamps;
    std::vector<std::string> SnowOrePatchLamps;

    void SetDefaults();
    int LevelLight(int timeOfDay) const;
    int AmbientLight(int theater, int timeOfDay) const;
    int VegetationMin(int landType) const;
    int VegetationMax(int landType) const;
};

// ============================================================================
// MapRegion - one region record of the RMG region system
//
// Vanilla keeps 0x50-byte region objects in the global array dword_ABDF94
// (count dword_ABDFA0); sub_58BF70 constructs them and sub_5AC290 removes them.
// Fields are added as the stage that uses them is replicated; the offsets below
// are the vanilla ones (Init regions = sub_58C800 / sub_58CF90 / sub_58D010,
// Making regions = sub_58EBC0 / sub_58EF10 / sub_5A19E0 / sub_578E60 /
// sub_5A17F0).
//
//   vanilla offset  field         meaning
//   +0x04           neighbours    pointer to the DynamicVectorClass<int> that
//                                 sub_58F0C0 builds and sub_58EF10 frees: the ids
//                                 of the regions touching this one. Modelled as a
//                                 plain vector; sub_58BF70 leaves it empty (the
//                                 ctor stores 0 at +0x04).
//   +0x08           id            region id, also stamped into work[+56]
//   +0x0C           cellCount     number of cells the region covers
//   +0x10           level         the Level the region sits on
//   +0x14           waterFamily   byte: 1 when the seed cell is a water / shore
//                                 family tile
//   +0x1A           mergeSettled  byte: the "Making regions" merge-pass flag.
//                                 0 = still to be settled; sub_58EBC0 settles
//                                 the small non-water regions by writing 1
//                                 (0x58eded) and sub_58D620 refuses to split a
//                                 region that already carries 1 (0x58d631).
//                                 sub_58BF70 initialises it to 0 (0x58bfc1) and
//                                 AssignRemainingCells stamps its argument -
//                                 0, as the stage calls it - over it (0x58d055).
//   +0x1B           rampFlag      byte: 1 from the constructor (0x58bfc4), cleared
//                                 by sub_5905D0 when it could not carve a single
//                                 ramp towards a neighbour (0x590a4f, `*(this+27)
//                                 = 0`).
//   +0x28           cells         the embedded DynamicVectorClass<Cell> at
//                                 +0x28 (vtable +0x28, Items +0x2C, Capacity
//                                 +0x30, IsInitialized byte +0x34, IsAllocated
//                                 +0x35, Count +0x38, Growth +0x3C): the packed
//                                 coords of every cell the region covers.
//                                 sub_58BF70 constructs it empty, sub_58EBC0's
//                                 first loop clears it (vtable +0x0C call) and
//                                 then refills it, and sub_58C800 appends the
//                                 cells it grows. Modelled as a plain vector;
//                                 the clear / free are the vector's own.
//   +0x24           consumed      byte: set by SplitOrDropRegion when the record
//                                 it created was handed over to a neighbouring
//                                 region (0x58e4eb). SplitOrDropRegion's own tail
//                                 and the phase-5 skip both test it (0x58e52e /
//                                 0x58dfaf); sub_58BF70 initialises it to 0
//                                 (0x58be0e area: `*(this + 36) = 0`).
//   +0x40           bounds        the bounding rect sub_58EBC0 grows over the
//                                 same cells: {minX, minY, width, height},
//                                 reset to {9999, 9999, 0, 0} per region before
//                                 the rescan (0x58ec17 / 0x58ec98).
// ============================================================================
struct MapRegion
{
    // +0x00 the pick list sub_594870 leaves behind: the starting-point cells
    //   sub_594F40 chose for this region, with the ones actually stamped as
    //   waypoints removed from the front, so the leftovers stay for whatever
    //   wants them next. The vanilla keeps the vector OBJECT here (releasing the
    //   previous one through its vtable before storing a new one); the port
    //   keeps a plain vector.
    std::vector<CellStruct> startPointPicks;
    std::vector<int> neighbours;  // +0x04 the neighbour-region id vector
    int  id;           // +0x08
    int  cellCount;    // +0x0C
    int  level;        // +0x10
    bool waterFamily;  // +0x14 (byte)
    unsigned char mergeSettled;  // +0x1A (byte)
    unsigned char rampFlag;      // +0x1B (byte)
    int  startingPoints;         // +0x20 how many starting points this region was given
    unsigned char consumed;      // +0x24 (byte)
    std::vector<CellStruct> cells;  // +0x28 embedded DynamicVectorClass<Cell>
    MapRectTag bounds;              // +0x40 { minX, minY, width, height }
};

// ============================================================================
// OverlayTypeInfo - one entry of the port's OverlayTypeClass stand-in
//
// CellClass::RecalcAttributes (sub_47D2B0) reads exactly three fields off the
// overlay type it finds in cell->OverlayTypeIndex:
//     LandType            - 0..11, the LandType_* enum
//     Tiberium            - "this overlay is ore"
//     NoUseTileLandType   - "ignore the tile's land type"
// OverlayTypeClass::LoadFromINI (0x5FE770) fills them from the rules INI, and
// then rewrites LandType_Clear to LandType_Tiberium whenever Tiberium is set:
//     if (Tiberium && LandType == Clear) LandType = Tiberium;
// which is how [GEM01] ("Tiberium=yes", its "Land=" commented out) ends up as
// LandType_Tiberium.
//
// Overlay IDs follow the ordered, unique names in [OverlayTypes]. The INI
// keys label entries and may have gaps. An out-of-range ID uses clear land.
// ============================================================================
struct OverlayTypeInfo
{
    std::string name;
    bool present;               // named by [OverlayTypes]
    int  landType;              // LandType_* (0..11)
    bool tiberium;              // "Tiberium="
    bool noUseTileLandType;     // "NoUseTileLandType="

    // The four more fields sub_483C80 (the passability pass) reads off the
    // overlay: "Crushable" comes from the base ObjectTypeClass::LoadFromINI
    // (0x5F92D0), the other three from OverlayTypeClass::LoadFromINI (0x5FE770).
    bool crushable;             // "Crushable="
    bool wall;                  // "Wall="
    bool isARock;               // "IsARock="
    bool isRubble;              // "IsRubble="

    // The overlay's radar colour, "RadarColor=R,G,B" (ore types may take theirs
    // from [Riparius]/[Cruentus]/[Vinifera]/[Aboreus] "MinimapColor=" instead).
    // The map preview (FA2sp SaveMap.cpp) paints the cell with this colour.
    unsigned char radarR;
    unsigned char radarG;
    unsigned char radarB;

    OverlayTypeInfo()
        : present(false), landType(0), tiberium(false)
        , noUseTileLandType(false), crushable(false), wall(false)
        , isARock(false), isRubble(false)
        , radarR(0), radarG(0), radarB(0)
    {}
};

// ============================================================================
// PassabilityType - CellClass::Passability (YRpp GeneralDefinitions.h:729, same
// order as the engine's enum).
// ============================================================================
enum PassabilityType
{
    PassabilityType_Passable     = 0,
    PassabilityType_Crushable    = 1,
    PassabilityType_Destroyable  = 2,   // tree or wall
    PassabilityType_Beach        = 3,
    PassabilityType_Water        = 4,
    PassabilityType_HasFreeSpots = 5,
    PassabilityType_Impassable   = 6,
    PassabilityType_OutsideMap   = 7,
};

// ============================================================================
// CellLevelPassability - one entry of the two parallel "cell attributes" arrays
//
// Vanilla keeps them on MouseClass::Instance:
//     LevelAndPassability              (CellLevel + CellPassability)
//     LevelAndPassabilityStruct2pointer
// and addresses both through sub_56D3F0, whose index is
//     x + y * (W' + H' + 1)   clamped into [0, count)
// i.e. exactly the work array's own indexing. RecalcAttributes ends every path
// by copying the cell's Level into both arrays and its Passability into the
// first one.
// ============================================================================
// YRpp's CellLevelPassabilityStruct (MapClass.h:33) is FOUR bytes, not three
// ints:
//     +0  char            CellPassability
//     +1  char            CellLevel
//     +2  unsigned short  ZoneArrayIndex
// The layout matters: the zone rebuild walks this array with a 4-byte stride and
// clears the third byte with `*(i + 2) = 0`, and GetMoveError indexes
// MovementZones with ZoneArrayIndex.
struct CellLevelPassability
{
    uint8_t  cellPassability;    // +0
    uint8_t  cellLevel;          // +1
    uint16_t zoneArrayIndex;     // +2
};

// ============================================================================
// MapStructure - one entry of the map's building list.
//
// The "B" route for the objects the generator places (so far only the bridge
// repair hut of sub_5904B0): instead of instantiating a live BuildingClass and
// threading it onto the cell's object chain, the port appends a record here. The
// fields are exactly what the .map [Structures] section needs - the type's INI
// name, the cell, the owner and the facing - so the output stage can be added
// later without touching the generation code.
//
// The cell additionally carries AltCellFlags_ContainsBuilding, which stands in
// for the side effect vanilla's Unlimbo has (a non-empty object chain): the
// placer of sub_5904B0 must not drop a second hut on an already occupied cell.
// ============================================================================
enum class MapStructurePurpose { NeutralTech, BridgeRepair };

struct MapStructure
{
    CellStruct  coords;
    const char* typeName;    // the [BuildingTypes] name, e.g. "CABHUT"
    const char* houseName;   // the owner section, e.g. "Neutral House"
    int         facing;      // DirType_* (North = 0)
    MapStructurePurpose purpose = MapStructurePurpose::NeutralTech;
    uint8_t techPlayers = 0;   // Starting players credited for this neutral building.

    MapStructure()
        : coords(), typeName(nullptr), houseName(nullptr), facing(0)
    {}

    MapStructure(CellStruct cell, const char* type, const char* house, int face,
                 MapStructurePurpose use=MapStructurePurpose::NeutralTech)
        : coords(cell), typeName(type), houseName(house), facing(face), purpose(use)
    {
        // Old frozen records predate the explicit purpose field.
        if(type && !std::strcmp(type,"CABHUT"))purpose=MapStructurePurpose::BridgeRepair;
    }
    bool ShouldExport(bool withTech) const { return withTech || purpose==MapStructurePurpose::BridgeRepair; }
};

// ============================================================================
// MapTerrainObject - one entry of the map's terrain-object list.
//
// The "B" route for the terrain objects sub_5A28C0 creates on an ore field
// (the ore decoration trees). Vanilla builds a live 0xE0-byte object and places
// it with two engine calls:
//     index = sub_71DD80("TIBTRE0n");       // name -> type array index
//     sub_71BB90(obj, GlobalTypeArray[index], &coords);
// The port has no object system, so the placement is recorded here instead -
// exactly what the .map [Terrain] section needs (the type's INI name and the
// cell). Only three names exist: TIBTRE01 / TIBTRE02 / TIBTRE03.
// ============================================================================
struct MapTerrainObject
{
    CellStruct  coords;
    const char* typeName;    // "TIBTRE01" .. "TIBTRE03"

    MapTerrainObject()
        : coords(), typeName(nullptr)
    {}

    MapTerrainObject(CellStruct cell, const char* type)
        : coords(cell), typeName(type)
    {}
};

// ============================================================================
// StartingPointRecord - one entry of the port's starting-point ledger.
//
// The vanilla's starting-point stage writes the scenario state directly:
// ScenarioClass::Waypoints (through sub_68BF50), bit 4 of the cell's Flags
// word, and the eight dwords at ScenarioClass+0x11C0. The port has no
// ScenarioClass, so route B is used again: the same information is recorded
// here (and in `waypoints_`), which is what the .map writer will read for
// [Waypoints] and the start positions.
//
//   index   the waypoint number the entry was stamped as. sub_594B50 hands
//           sub_594870 a running offset, so the first starting point is
//           waypoint 0 - the first house slot - and they count up.
//   coords  the starting-point cell, i.e. the cell carrying Flags bit 4.
// ============================================================================
struct StartingPointRecord
{
    int        index;
    CellStruct coords;

    StartingPointRecord() : index(0), coords() {}
    StartingPointRecord(int idx, CellStruct cell) : index(idx), coords(cell) {}
};

// ============================================================================
// NeutralTechBuilding - a candidate from the rules and art INIs, with its
// score for balancing access to neutral technology.
//
// The rectangle comes from the art INI's Foundation=WxH for the type (see
// LoadNeutralTechBuildings), and the engine's own list is the very same shape.
// What the whole chain resolves to:
//   BuildingTypeClass::LoadFromINI  0x461532 - 0x461541
//       FoundationData (+0x0DFC) = 0x89C900 + Foundation * 120
//   -> the per-enum table at 0x89C900, 120 bytes (30 CellStructs) per slot:
//      the cells, the (0x7FFF,0x7FFF) terminator, then zero padding.
//   sub_45B1C0 fills that table, writing each foundation's cells ROW-MAJOR from
//      (0,0): 2x1 is {(0,0),(1,0)}, 2x2 is {(0,0),(1,0),(0,1),(1,1)}, ...
//   BuildingTypeClass::GetFoundationData  0x45EC20 (vtable + 0x90)
//      is a getter: it ignores its includeBib argument, answers the field, and
//      answers an empty list (nothing but the terminator) when the field is 0.
// So the foundation cells are base + (col, row) for col in [0, W) and
// row in [0, H), with the position cell at the rectangle's first cell - exactly
// what the port walks. The art INI's AddOccupy / RemoveOccupy keys feed the
// separate FoundationOutside field, not this list.
// ============================================================================
struct NeutralTechBuilding
{
    char name[32];      // the [BuildingTypes] name, e.g. "CAOILD"
    int  width;         // Foundation W (the art INI's "WxH", first number)
    int  height;        // Foundation H
    int  score = 6;      // Default for additional tech buildings supplied by a mod.

    NeutralTechBuilding() : width(1), height(1) { name[0] = '\0'; }
};

// ============================================================================
// MultiplayerHouse - one entry of the map's [Houses] ledger in the multiplayer
// (.yrm) layout, i.e. one country of the rules INI's [Countries] section.
//
// FA2's multiplayer branch (CHouses::OnPreparehouses, Houses.cpp:253-284) walks
// rules [Countries] and, for every country, registers the country itself as a
// map house and fills its property section:
//     [Houses]      <index>=<country>
//     [<country>]   IQ=0 / Edge=North / Color=<rules [<country>] Color> /
//                   Allies=<country> / Country=<country> / Credits=0 /
//                   NodeCount=0 / TechLevel=1 / PercentBuilt=0 /
//                   PlayerControl=no
// Note a multiplayer map carries [Houses] only - no [Countries] section; the
// shipped .yrm files match. The single-player layout is the other way round:
// [Houses] registers "<country> House" and [Countries] is written as well.
// ============================================================================
struct MultiplayerHouse
{
    char country[32];   // the rules [Countries] value, e.g. "Americans"
    char color[24];     // the rules [<country>] Color, e.g. "Gold"

    MultiplayerHouse() { country[0] = '\0'; color[0] = '\0'; }
};

// ============================================================================
// TileCellAttr - one cell of one isotile's TMP image
//
// CellClass::RecalcAttributes reaches four helpers that all answer a question
// about "cell Height of tile T", and every one of them reads the tile's TMP
// image:
//     sub_544C20(tile, 0, Height)  does that cell carry an image frame?
//     sub_544BE0(tile,    Height)  its LandType (via the terrain-type table)
//     sub_5471B0(tile,    Height)  its ramp type
//     sub_547150(tile,    Height, &cellsInX, &yAdjust)
// The TMP layout LoadFromFile (0x547020) reads is:
//     +0   int32 CellsInX
//     +4   int32 CellsInY
//     +8   int32 cellWidth
//     +12  int32 cellHeight
//     +16  int32 offset[CellsInX * CellsInY]   file offset of each cell's data
// and the per-cell data (extra) carries:
//     +41  byte  terrain type (0..15) -> LandType through kLandTypeFromTerrain
//     +42  byte  ramp type
//     +43  byte  radar red   left    +46  byte  radar red   right
//     +44  byte  radar green left    +47  byte  radar green right
//     +45  byte  radar blue  left    +48  byte  radar blue  right
// A zero offset means the cell has no frame at all.
//
// The six radar bytes are the ones FA2's minimap reads verbatim
// (XCC_GetTMPTileInfo's lpRgbLeft / lpRgbRight, MissionEditorPackLib.cpp:631):
// every map cell paints TWO radar pixels from its (tile, sub-tile) frame, the
// left one from +43..+45 and the right one from +46..+48.
// ============================================================================
struct TileCellAttr
{
    bool          hasFrame;      // the TMP offset entry was non-zero
    unsigned char terrainType;   // extra[+41]
    unsigned char rampType;      // extra[+42]
    unsigned char heightOffset;  // extra[+40]
    unsigned char flags36;       // extra[+36], read as a dword by sub_547150
    int           cellsInX;      // the TMP header, repeated per cell (sub_547150)
    int           cellsInY;      // the TMP header, repeated per cell (sub_547150)
    int           extra4;        // extra[+4]  - sub_547150's Y adjustment
    int           extra24;       // extra[+24] - sub_547150's Y adjustment

    // The frame's radar pixels; see above. All zero when the TMP header is too
    // short to carry them.
    unsigned char radarRedLeft;
    unsigned char radarGreenLeft;
    unsigned char radarBlueLeft;
    unsigned char radarRedRight;
    unsigned char radarGreenRight;
    unsigned char radarBlueRight;
};

// ============================================================================
// GroundTypeInfo - one entry of GroundType::Array (0x89EA40, 12 entries)
//
// YRpp MapClass.h:14 spells it { float Cost[8]; bool Buildable; }, filled from
// the rules INI's per-floor sections - the twelve section names are exactly the
// LandType strings:
//     [Clear] [Road] [Water] [Rock] [Wall] [Tiberium]
//     [Beach] [Rough] [Ice] [Railroad] [Tunnel] [Weeds]
// Each section carries one percentage key per speed type (Foot, Track, Wheel,
// Float, Hover, Amphibious, FloatBeach) plus Buildable. Cost[2] is the WHEEL
// column - the one sub_483C80 tests to decide whether a cell can be crossed.
// ============================================================================
struct GroundTypeInfo
{
    float cost[8];              // speed-type multipliers, in SpeedType order
    bool  buildable;

    GroundTypeInfo()
    {
        for (int i = 0; i < 8; ++i)
            cost[i] = 0.0f;
        buildable = false;
    }
};

// ============================================================================
// TiberiumInfo - one entry of TiberiumClass::Array
//
// rulesmd.ini lists the ore types in [Tiberiums] (Riparius, Cruentus, Vinifera,
// Aboreus) and each one's own section carries an "Image=" NUMBER, which
// TiberiumClass::LoadFromINI (0x721A50) turns into a hard-coded overlay type:
//     Image = 2 -> OverlayTypeClass::Array[27]     (the gem floor)
//     Image = 3 -> OverlayTypeClass::Array[127]
//     Image = 4 -> OverlayTypeClass::Array[147]
//     Image = anything else, 1 included -> Array[102]
// and then sets NumImages = 12, NumFrames = 12 and the +0xEC field = 8
// (0x721cc6 `mov dword ptr [esi+0ECh], 8`).
//
// ToTiberiumIdx (0x5FDD20) walks this table asking whether an overlay index
// falls in [overlayStart, +NumImages) or in the +0xEC-long block right after
// it, and answers the ore's own index when it does.
// ============================================================================
struct TiberiumInfo
{
    int overlayStart;   // Image->ArrayIndex, the hard-coded overlay above
    int numImages;      // 12
    int extra;          // the +0xEC field, 8
    int arrayIndex;     // the ore's own index - what ToTiberiumIdx returns
};

// ============================================================================
// RandomMapGenerator - terrain generation body
//
// GenerateMapBody replicates the RNG-relevant core of sub_599650:
//   1. rng_.Seed(seed)          (sub_598960: qmemcpy(&dst_, Seed(this[29])))
//   2. ReInitMapData()          (sub_5981F0, no RNG consumption)
//   3. CalcMapSize()            (0x599665 - 0x59976a)
//   4. InitCells()              (CreateEmptyMap semantics, 512-stride slots)
//   5. InitWorkArray()          (0x59a2fa - 0x59a37f, 80 * workSide^2 bytes)
//   6. FillWorkCoords()         (0x59a385 - 0x59a3dc, iterator order)
//   7. random25Flag_            (0x59a4cc, exactly ONE Random() call)
//
// Verified via xrefs of dst_ (0xABE890): no other RNG consumer runs between
// the seeding in sub_598960 and sub_59A6C0 terrain generation.
// ============================================================================
// One footprint cell outcome of a CliffSet piece stamped during PlaceCliffs
// (genCode == -1). ok == 0 means the cell already carried a cliff-family tile
// (a CliffRamp or an earlier CliffSet piece) and was skipped / aborted past.
// ?? isotile ???????(? MapGenRiver.cpp ?????,???????,
// ?????? MapGenTerrainShape.cpp ???? FootprintForTile ??,
// ????????? static const ??)?
//
//   w / h   ????? / ??
//   mask    ????,bit = row * w + col
//   z       ???????????? Level ??,???????(4 = ?,0 = ?)
struct IsoFootprint
{
    int                w;
    int                h;
    unsigned long long mask;
    signed char        z[24];
};

struct CliffStampOutcome
{
    int16_t ox, oy;      // piece stamp origin
    int16_t x, y;       // footprint cell coords
    uint8_t slot;       // 1..40 CliffSet slot of the piece
    uint8_t h;          // footprint h index (row * w + col)
    int8_t  z;          // piece z offset (4 = wall, 0 = foot)
    uint8_t ok;         // 1 stamped, 0 blocked
};

// ============================================================================
// [????] ???????????(???,???)
//
// ???????,??????????????????,????????
// ??????????? rmg_diag.log,???? terrainAudit_ ??
// ?????? tile ??????,O(N)?
// ============================================================================
struct TerrainAuditStats
{
    // ---- ???? ----
    int cells = 0;              // ?????
    int waterCells = 0;         // ???
    int shoreCells = 0;         // ????(ShorePieces 42 ?)
    int cliffCells = 0;         // CliffSet ??(40 ?)
    int rampCells = 0;          // CliffRamps ??(20 ?)
    int waterCliffCells = 0;    // Complete native WaterCliffs family frames.
    int bareCells = 0;          // ???(0 / 0xFFFF)
    int highCells = 0;          // ???????(????)

    // ---- ????(??????;footprint ??????????)----
    int cliffAdjWater = 0;      // CliffSet ? 8 ???
    int cliffAdjShore = 0;      // CliffSet ? 8 ?????
    int shoreAdjCliff = 0;      // ??? 8 ?? CliffSet ?
    int rampAdjWater = 0;       // CliffRamps ? 8 ???

    // ---- ??? ----
    int levelStepOver4 = 0;     // 4 ? |?Level| > 4 ???(???????)
    int plateauBlocks = 0;      // ?????? 4 ?????
    int cliffContourEdges = 0;
    int cliffContourTurns = 0;
    int cliffContourBends = 0;
    int longestStairRun = 0;    // ?? 2x2 mask ???????????
                                // (???????????:????????)

    // ---- ???? ----
    int cliffSlotKinds = 0;     // ????? CliffSet slot ??(1..40)
    int shoreVariantKinds = 0;  // ???????????(1..42)
    int longestCliffRun = 0;    // ? tile ??? X / Y ??????
    int longestShoreRun = 0;    // ? tile ??? X / Y ??????

    // ---- ?? footprint ???? ----
    int cliffPartial = 0;       // ???? footprint ?????????????
    int fallbackPieces = 0;     // ?????????
    int seamFixes = 0;          // ????????/??
    int connectionHardErrors = 0;
    int cliffOpenPorts = 0, shoreOpenPorts = 0;
    int structuralOverlaps = 0, fillerOnlyLoops = 0;
};

class RandomMapGenerator;

enum class MapGenerationStage
{
    Initialize, Terrain, ShorePreparation, Regions, StartingContent, Hills,
    Surface, WaterDecoration, FinalAudit, Complete
};

const char* MapGenerationStageName(MapGenerationStage stage);

enum class MapTerrainBranch { Dry, InlandWater, Ocean };

// The visible denominator and the main-island silhouette before inland water,
// with any mainland bridge approaches included in the same budget.
struct PrimaryIslandFootprint
{
    int visibleCells = 0;
    int targetCells = 0;
    int cells = 0;
    bool plannedRimBays = false;

    int MinimumCells() const { return (visibleCells*35+99)/100; }
    int MaximumCells() const { return visibleCells*55/100; }
};

enum class MapFallbackMode { None, AlternateWater, OptionalHighway, Flat, SmallerStartingArea };
const char* MapFallbackModeName(MapFallbackMode mode);

struct MapGenerationOptions
{
    // Optional theater slope frames in SlopeSetPieces order.
    const std::vector<std::vector<TileCellAttr>>* slopeOverrides = nullptr;
    // Called after each completed stage. The map is borrowed for the call.
    void (*observe)(void* context, MapGenerationStage stage, const RandomMapGenerator& map) = nullptr;
    void* context = nullptr;
    // Allow alternate whole-map and regional layouts after a hard failure.
    bool recoverTerrain = true;
    // Standalone maps can make room for playable starts on a tiny fallback map.
    bool allowFallbackResize = false;
};

struct MapFallbackInfo
{
    MapFallbackMode mode = MapFallbackMode::None;
    MapGenerationStage rejectedStage = MapGenerationStage::Initialize;
    int hardErrors = 0;
    std::string reason;
};

struct MapGenerationResult
{
    MapGenerationStage stage = MapGenerationStage::Initialize;
    MapTerrainBranch terrain = MapTerrainBranch::Dry;
    unsigned mapSeed = 0;
    int terrainAttempt = 0;
    std::string reason;
    MapGenConnections::Audit audit;
    MapFallbackInfo fallback;

    bool Succeeded() const { return stage == MapGenerationStage::Complete; }
};

class RandomMapGenerator
{
    friend struct TerrainConnectionTool;
public:
    static constexpr int kMaxTerrainLevel = 12;
    static int LandTypeFromTerrainType(int terrainType);

    RandomMapGenerator();
    ~RandomMapGenerator();

    // Runs initialization through final audit. Consume cells and objects only on success.
    [[nodiscard]] MapGenerationResult GenerateMap(const MapGenConfig& cfg,
                                                  const MapGenerationOptions& options = {});
    bool GenerateMapBody(const MapGenConfig& cfg);

    // Re-initialize map data from RMGMD.INI (replicates sub_5981F0)
    //
    // [FA2sp] Only reads the file when s_bLoadRmgmdIni is true (default false:
    // the editor extension feeds the settings from its own dialog instead).
    bool ReInitMapData();

    // Load RMGMD.INI for standalone generation.
    static bool s_bLoadRmgmdIni;

    // Loose INI directory for the diagnostic harness, with a trailing separator.
    static std::wstring s_gameIniDir;

    // Resolve an INI to a logical asset name or a loose file for the harness.
    static bool ResolveGameIni(const wchar_t* fileName, wchar_t* out, int outSize);

    // [FA2sp] When set, all INI reads go through this instead of the disk.
    static RmIniSource* s_iniSource;

    // [FA2sp] Push the settings collected by the host UI. Must be called before
    // GenerateMapBody(): RollGlobalOptions already reads VegetationMin/Max.
    // (The getter already exists further down, next to the other accessors.)
    void SetSettings(const RMGSettings& s) { settings_ = s; }

    // ---- [FA2sp] host data injection -------------------------------------
    // When s_bUseHostData is true, GenerateMapBody skips the six Load* passes
    // (theater INI walk, TMP parsing, rules INI reads) and uses whatever the
    // host pushed through the setters below. The editor extension feeds FA2's
    // already-parsed theater/rules tables and TMPs pulled out of the game MIX,
    // so nothing is loaded from disk at generation time.
    static bool s_bUseHostData;

    // [FA2sp] Parse one TMP from a memory buffer. Same layout the file loader
    // uses, so the host can pull the bytes out of a MIX and reuse this parser.
    // An empty `out` means "no image" - the cell-attribute pass treats it so.
    static void ParseTmpBuffer(std::vector<TileCellAttr>& out,
                               const unsigned char* data, int size);

    void SetTileCellAttrs(std::vector<std::vector<TileCellAttr> > v)
    {
        tileCellAttrs_.swap(v);
    }
    void SetOverlayTypes(std::vector<OverlayTypeInfo> v) { overlayTypes_.swap(v); }
    void SetGroundTypes(std::vector<GroundTypeInfo> v) { groundTypes_.swap(v); }
    void SetTiberiums(std::vector<TiberiumInfo> v) { tiberiums_.swap(v); }
    void SetNeutralTechBuildings(std::vector<NeutralTechBuilding> v)
    {
        neutralTechBuildings_.swap(v);
    }
    void SetMultiplayerHouses(std::vector<MultiplayerHouse> v)
    {
        multiplayerHouses_.swap(v);
    }

    // Theater tile-family indices (IsometricTileTypeClass::ReadINI, 0x545150).
    // Reads the [General] keys ShorePieces / WaterSet / CliffSet / GreenTile /
    // ClearToGreenLat / WaterfallEast / WaterfallWest / WaterfallSouth /
    // WaterfallNorth from TEMPERATMD.INI (theater 0) or SNOWMD.INI (theater 1)
    // next to the executable into shorePieces_, waterTileIndex_,
    // shoreTileIndex_, greenTileIndex_, clearToGreenLatIndex_ and
    // waterFamily4Base_. Missing keys or a missing file leave -1.
    void LoadTheaterTiles(int theater);

    // Regular terrain generation (replicates sub_59A6C0).
    // Segment 1 (0x59a724 - 0x59a738): flood every diamond cell with the
    // water base tile (game global nIdx = WaterSet).
    // Segment 2 (0x59a6f6 - 0x59a718): dispatch to the land type generator.
    // Segments 3-6 (isolated water fill, sub_57A0C0 smoothing, work array
    // reset, coast grass pass) are NOT implemented.
    void GenerateTerrain(std::optional<uint32_t> requestedSeed = std::nullopt);
    void PrepareInitialIslandCoast();
    void GenerateIslandRivers();

    // Allocate the source islands before tracing shores or building relief.
    void GenerateArchipelago();
    void GenerateContinent();
    void GenerateTeamContinent(uint32_t requestedSeed);

    static constexpr int kPrimaryIslandEdgeInset = 3;
    // The projected axes advance by two units per map column or row.
    static constexpr int kPrimaryIslandEdgeLimit = 2*kPrimaryIslandEdgeInset+1;
    MapGenConnections::XY ProjectPrimaryIslandCell(MapGenConnections::XY at) const;
    int PrimaryIslandEdgeDistance(MapGenConnections::XY at) const;
    struct TeamIslandChannel {
        bool horizontal = false;
        // One pair of bank limits per station along the channel, in the
        // projected axes returned by ProjectPrimaryIslandCell.
        std::vector<std::pair<int,int>> banks;
    };
    TeamIslandChannel PlanTeamIslandChannel(const MapRectTag& visible, bool horizontal) const;
    int GrowIslandMass(const MapRectTag& bounds, int center, int landBudget, int minimumLand, int shapeFamily = -1,
        const TeamIslandChannel* channel = nullptr, bool beyondChannel = false);
    std::vector<int> AllocatePrimaryIslandLand(const std::vector<int>& weights, const std::vector<int>& coreRoom) const;
    bool GrowArchipelagoMasses(const MapRectTag& visible, const std::vector<MapRectTag>& seedAreas,
        unsigned layoutAttempt, uint16_t previousConflict, uint16_t& conflict);
    void DivideIslandSeedAreas(std::vector<MapRectTag>& areas, int count, const MapRectTag& rect);

    // Common generator prologue: iterate all cells in diamond order and
    // clear the work occupancy mark (data[15], byte 60). Verbatim prologue
    // of sub_59AD10 (0x59ad5e) / sub_59AFA0 (0x59b043) / sub_59B200 (0x59b063).
    void ClearWorkOccupancy();

    // Special terrain generation (replicates sub_59C580).
    // Vanilla dispatch (sub_598960 @ 0x598aed - 0x598b0d):
    //   if (this[15] == 3 || this[15] == 4) {   // Inland / Mountainous
    //       if (this[19])                       // water amount nonzero
    //           sub_59C580(this);
    //   }
    //   else
    //       sub_59A6C0(this);                   // -> GenerateTerrain()
    // Unlike sub_59A6C0 (flood all water, then grow land), the LandType 3/4
    // base map stays all-land (cell reset leaves IsoTileTypeIndex = 0), so
    // this generator carves the special features (water / lake patches) -
    // the inverse role. Full annotated walkthrough: sub_59C580_??.md.
    // Implemented: prologue (preparation, ++genCode_) + river stage dispatch
    //              (up to 10 GenerateRiver tries, first success stops) +
    //              river start / angle / width / length initialization
    //              (sub_59D510 head, 0x59d541 - 0x59d925) + the lake stage
    //              (10 tries, first success bumps the generation code).
    void GenerateSpecialTerrain(bool allowWaterfalls = true);

    // Complete shoreline geometry before any ramps, cliffs or bridges.
    void PrepareWaterShores();
    // Retile ordinary, level water at the end of the shared pipeline.
    void DecorateWaterTiles();

    // Init-regions stage (replicates the "RMG: Init regions" stage of
    // sub_598960, 0x598C24 - 0x598D42; its debug string sits at 0x82BED8 and is
    // referenced only from 0x598C24). Runs for every land type, right after the
    // water-detail pass, and does:
    //   1. reset the work region marks (work[+56] = -1, work[+60] = -1)
    //   2. tear the previous region objects down
    //   3. reset the region-id counter (dword_ABED14)
    //   4. seed regions from the water-family / green-ground cells
    //   5. grow the body of every water region
    //   6. assign the cells step 4 left unassigned
    // Implemented: the stage body and every subordinate it calls -
    // ReleaseRegionObject, SeedRegionsFromWaterCells, the shared builder
    // BuildRegionFromCell, CollectRegionBoundary, GrowRegionBody,
    // SweepRegionBody and AssignRemainingCells.
    // Decompile: the sub_598960 slice in 598C24_InitRegions.c, with 58CF90.c /
    // 58D010.c / 5AC290.c / 58E740.c / 58E9B0.c / 58C800.c / 58D410.c /
    // 58BF70.c / 4867B0.c / 5AC370.c / 42F7C0.c.
    void InitRegions();

    // Making-regions stage (replicates the "RMG: Making regions" stage of
    // sub_598960, 0x598D44 - 0x598E1E; its debug string sits at 0x82BEEC and is
    // referenced only from 0x598D44). Runs right after InitRegions and before
    // the "Recalculating cell attributes" stage. Body:
    //   if (landType == 4 || landType == 3)          // 0x598d58-0x598d60
    //   {
    //       sub_58EBC0();                            // rebuild bodies + settle
    //       sub_58EF10();                            // re-seed + adjacency + ramps
    //       sub_5A19E0(this);                        // cliff edge Level fix-up
    //       sub_578E60(0, -1);                       // cliff placement driver
    //       sub_5A17F0(this);                        // cliff correction pass
    //   }
    //   sub_59B740(this);                            // 0x598e1a, every land type
    // The UI / session / psub_48D1D0 tail of the vanilla stage (0x598d87 -
    // 0x598e18) is deliberately not ported - it touches neither the work array,
    // the region array, the cells nor the RNG, and this tool only generates
    // maps. Decompile: 598D44_MakingRegions.c and the call-tree files it lists.
    bool MakeRegions(bool allowSmallerStartingAreas = false, MapGenConnections::Audit* failedAudit = nullptr,
        bool allowLayoutRecovery = true);

    // The "RMG: Recalculating cell attributes" stage (0x598e1f - 0x598e9e): walk
    // the diamond calling RecalcAttributes(cell, -1). The same stage runs three
    // more times later in the flow (after tiberium, before the hills, after the
    // LATs).
    void RecalculateCellAttributes();

    // ========================================================================
    // [????] ????? pass(????? MapGenTerrainShape.cpp)
    //
    // ????:
    //   * ??????????? rng_,????????? CoordHash,??
    //     ???????????????(?????????)?
    //   * ??????????????????????,?????????
    // ========================================================================

    // ???????:?? + ? salt ???
    static uint32_t CoordHash(int x, int y, uint32_t salt);

    // ? [base, base + count) ?? hash ?????,?? avoid1 / avoid2?
    // ???? SelectShoreTile / PlaceCliffPiece / ResolveCliffVariant ??
    // roll % 3 ? roll & 1:??????????,???????????
    static int PickVariant(int base, int count, int avoid1, int avoid2,
                           uint32_t hash);

    // ??????(???):?????????????? rmg_diag.log?
    // ?????,???????
    MapGenConnections::Audit FinalTerrainAudit();
    MapGenConnections::Snapshot CaptureTerrainCatalogue() const;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
    void SaveContourStage(const std::wstring& prefix,
        const MapGenConnections::Snapshot* proposal = nullptr, bool includeObjects = false) const;
#endif
    MapGenConnections::Issue CheckPlannedContours(const char* stage,const MapGenConnections::Snapshot* draft=nullptr) const;
    MapGenConnections::Snapshot CaptureTerrainConnections(bool reservePrimaryIslandCliffs = true,
        bool reserveStarts = true) const;
    MapGenConnections::Audit AuditTerrainConnections(const char* phase=nullptr) const;
    MapGenConnections::Audit AuditTerrainConnections(const MapGenConnections::Snapshot& scene, const char* phase) const;
    std::optional<MapGenConnections::XY> FixedTerrainConflict(const MapGenConnections::Snapshot& scene) const;
    bool FitsFixedTerrainFrame(MapGenConnections::XY at, const MapGenConnections::Cell& frame,
        const MapGenConnections::ShapeCatalogue& shapes) const;
    bool ApplyTerrainConnectionChanges(const MapGenConnections::Snapshot& scene,
        MapGenConnections::TerrainCells::Entries* pendingContours = nullptr);
    MapGenConnections::RepairResult RepairTerrainConnections(int candidateBudget=128,int commitBudget=8,
        MapGenConnections::RepairScope scope=MapGenConnections::RepairScope::All, bool regionWindows=false);

    // ????????(??? MapGenRiver.cpp,????????)?
    const IsoFootprint* FootprintForTile(int tile) const;

    // ?????????:MeanderCoastline / FillSmallWaterPockets /
    // SmoothCoastShape ?? pass ???(???? MapGenTerrainShape.cpp ?
    // #if 0 ??????)????? 2x2 / 2x3 ?????,????????,
    // ??????,???????

    // ??????:????????? + ???????? 1..6 ??????
    struct PlateauCandidate { int x, y, base; uint32_t rank; };
    struct PlateauArea {
        static constexpr int Minimum = 80;
        static constexpr int ReferenceDensity = 65;
        // One footprint scale for a dry massif and for a waterfall's dry body.
        // The caller further limits a draw by its connected, buildable room.
        static constexpr int Limit(int mapCells, int landCells) {
            return (std::min)(mapCells / 5, landCells * 2 / 5);
        }
        static constexpr int PlanningDensity(int density) {
            return (100 * density + ReferenceDensity / 2) / ReferenceDensity;
        }
        // Coordinate hashes keep the draw reproducible without advancing the
        // generator RNG. The site supplies its own feasible interval.
        static int Sample(int minimum, int maximum, uint32_t rank, int planningDensity = 100) {
            if (maximum < minimum) return 0;
            uint64_t fraction = rank;
            if (planningDensity > 100) {
                // Above the reference, shift the middle of the distribution
                // toward more land. Both ends stay available and the largest
                // sizes are not all clipped to the same area.
                // Mix the uniform draw with 1 - (1 - draw)^4. The latter
                // has a mean of .8 instead of .5, a 60% increase. This
                // lets the preference track the density above the reference.
                const uint64_t spare = UINT32_MAX - fraction;
                const uint64_t squared = (spare * spare) >> 32;
                const uint64_t larger = UINT32_MAX - ((squared * squared) >> 32);
                fraction += (larger - fraction) * (std::min)(60, planningDensity - 100) / 60;
            }
            return minimum + static_cast<int>((fraction * (maximum - minimum + 1)) >> 32);
        }
    };
    bool BuildCliffPlateaus(bool allowBentBanks = true, bool reuseWaterContacts = false);
    enum class MassifProfile { Plateau, Fitted, IslandShore, DryRidge, DetailedRidge, DetailedPlateau, WetBank };
    std::vector<float> MassifShapeScores(int rx, int ry, int layers, uint32_t seed,
        MassifProfile profile, int shapeFamily = -1, double spineScale = 1.0, bool accentBends = false) const;
    std::vector<int> PlateauFootprint(int rx, int ry, int layers, uint32_t seed,
        MassifProfile profile, bool accentBends, int* referenceArea) const;
    std::vector<int> PlateauContour(int rx, int ry, int layers, uint32_t seed,
        MassifProfile profile = MassifProfile::Plateau, bool accentBends = false,
        int* referenceArea = nullptr) const;
    std::vector<int> PlateauElevations(const std::vector<int>& distance, int rx, int ry,
                                      int layers, int base, uint32_t seed, bool basin,
                                      std::vector<CellStruct>* frontOpenings = nullptr,
                                      MassifProfile footProfile = MassifProfile::Plateau, bool accentBends = false,
                                      bool sculptShoulders = true, bool dominantBase = false) const;
    static int ShapeNoise(int x, int y, int scale, uint32_t seed);
    static int TerrainWaveNoise(int x, int y, int scale, uint32_t seed, MapGenControls::WaveRange wave);
    int CoastalCliffClearance(int x, int y) const;
    void NormalizeTerrainDatum();

    // ???????:???????????/???(?????????),
    // ?????????,???????????? region ?????
    void TrimUnwallableCliffRim(const std::vector<MapCell*>* window = nullptr);

    // ?????:?? 4 ? |?Level| > 4 -- CliffMask ?????? 4?,
    // ? 8 ???????????
    void EnforceMaxLevelStep();

    // ?? Builder4..7 ?????,??????????
    // lowId >= 0 ??????(0 ?????);-1 ?????
    bool StraightRampAt(MapRegion* owner, MapCell* highCell, int lowId, bool preview = false,
        int span = 8, CellStruct downhill = {}, const std::function<bool()>& fitsRoute = {});
    bool FitCliffRampAt(MapRegion* owner, MapCell* highCell, int lowId, int span = 8,
        CellStruct downhill = {}, const std::function<bool()>& fitsRoute = {});

    // ???????:??50????????,??????;?????????????
    void PlaceCliffRamps();
    void PlaceLongCliffRoutes();
    int RampSpacing() const;
    bool RampPlacementAllowed(int x,int y,int region,int level) const;
    bool VaryDryRampTread(const std::vector<MapCell*>& available, int high, int anchorX, int anchorY,
        const std::function<bool()>& fitsRoute = {},bool straightenLimit=false);
    void ShapeCliffRampDirections(bool allowFlankRefit = false);
    bool IsOrdinaryFusionShoulder(int x, int y, int level) const;
    void RecordBridge(int x,int y,int dx,int dy,int length);

    // ???????????;???????????

    // [???] ??????? RampRectClear ???????(? ConnectRegions)?
    // ???? (w+10)x(h+10) ??????????,???????????;
    // ?????????????(??????????? Level),?????,
    // ????????????,??????
    static bool s_relaxRampRect;

    // ??(??? 74..101):????????,????????????
    //
    // ?**??** BridgeSet ???(???????? + ????),??????
    // ?????:?????????????,????,????????
    // ??? `LinkSameLevelRegions` ????????(74+col%4 / 92 / 94 /
    // 96 / 98 + OverlayData),?????????????????????
    // ??????????,????????????????????
    struct LowBridgeSite {
        int x, y, dx, dy, length, level;
        uint32_t rank;
        int regionA = -1, regionB = -1;
    };
    struct HighwayOpenEnd {
        enum class Search { Normal, Complete, FirstCrossing };
        MapGenConnections::XY at;
        int direction, tile;
        Search search = Search::Normal;
        // A backed-up cap still aims beyond its original obstruction.
        MapGenConnections::XY barrierApproach{};
        int bearing = -1;
        const std::set<MapGenConnections::XY>* rejectedFronts = nullptr;
        // The first raw height edge that this cap must cross on its plan.
        int plannedCliffDistance = 0;
        bool regionalHeightField = false;
    };
    enum class LowBridgeApproach { Wood, Paved };
    enum class BridgeRepairHutTiming { AtPlacement, AfterRoads };
    struct StartingAreaPlan;
    // Both directions along an axis inspect the same three lanes. Cache
    // their native fit on one draft; each cap still filters its own lead-in.
    struct LowBridgeAnchorSurvey {
        std::array<std::unordered_map<uint64_t,std::optional<LowBridgeSite>>,2> anchors;
    };
    std::vector<LowBridgeSite> SurveyLowBridges(bool enforceIslandPolicy = true,
        LowBridgeApproach approach = LowBridgeApproach::Wood,
        const MapGenConnections::Snapshot* plannedTerrain = nullptr, const StartingAreaPlan* starts = nullptr,
        const HighwayOpenEnd* departure = nullptr, int lateralReach = 0, LowBridgeAnchorSurvey* anchorSurvey = nullptr);
    bool CanHostLowBridgeDeck(const MapCell* cell, int level, bool reserveStart = true,
        const StartingAreaPlan* starts = nullptr) const;
    bool TryPlaceLowBridge(const LowBridgeSite& site, bool required = false,
        BridgeRepairHutTiming huts = BridgeRepairHutTiming::AtPlacement);
    void RecordSourceIslands();
    void ReserveIslandEdgeWater();
    void ReserveIslandSeaLanes();
    void LockPlateauSeaPassages(MapGenConnections::Snapshot& scene) const;
    void PlanIslandShorePassages();
    void PlanIslandConnections();
    void PlaceRequiredIslandBridges(bool elevatedOnly = false,
        BridgeRepairHutTiming huts = BridgeRepairHutTiming::AtPlacement);
    bool AllowsIslandCrossing(MapGenConnections::XY first, MapGenConnections::XY last) const;
    bool HasRestrictedIslandCrossings() const;
    bool UsesIslandTeams() const;
    bool NeedsRequiredLandConnections() const;
    bool NeedsInlandConnections() const;
    bool AllowsHighwayMapExit() const;
    unsigned IslandHighwayRoll() const;
    bool PrefersIslandHighwaySplit() const;
    bool RequiresCoreHighway() const;
    bool IsReservedTerrainCorridor(int x, int y) const;
    int SourceIslandAt(MapGenConnections::XY at, int searchRadius = 3) const;
    std::vector<uint8_t> ChooseIslandTeams(const MapGenConnections::Snapshot& scene,
        const std::vector<MapGenConnections::XY>& starts);
    void SetIslandTeams(const std::vector<MapGenConnections::XY>& starts, const std::vector<uint8_t>& teams);
    std::vector<std::vector<MapGenConnections::XY>> IslandConnectionTargets(
        const MapGenConnections::Snapshot& scene, const MapGenConnections::WheelNetwork& routes,
        const StartingAreaPlan* plannedStarts = nullptr) const;
    using ElevatedBridgeHeads = std::array<MapGenConnections::XY,2>;
    struct ElevatedIslandLink {
        ElevatedBridgeHeads heads;
        ElevatedBridgeHeads landings;
    };
    struct IslandBridgePlan {
        std::vector<LowBridgeSite> low;
        std::vector<ElevatedIslandLink> elevated;
        std::set<MapGenConnections::XY> elevatedFootprint;
        bool connected = false;
    };
    IslandBridgePlan SelectRequiredIslandBridges(const MapGenConnections::Snapshot& scene,
        bool planPaving = false, const StartingAreaPlan* plannedStarts = nullptr);
    void AuditIslandConnections(const MapGenConnections::Snapshot& scene, std::vector<MapGenConnections::Issue>& issues,
        const MapGenConnections::WheelNetwork* repairableRoutes = nullptr) const;

    // Source labels predate rivers and raised relay islands. A channel cut
    // through one island may use the same internal crossings as inland.
    std::vector<int> sourceIslandLabels_;
    std::vector<int> sourceIslandSizes_;
    PrimaryIslandFootprint primaryIslandFootprint_;
    std::vector<MapGenConnections::XY> primaryIslandSeeds_;
    std::vector<int> primaryIslandIds_;
    // Team sizes in the order the primary islands are generated.
    std::vector<int> teamIslandPlayers_;
    std::vector<uint8_t> islandTeamMasks_;
    IslandBridgePlan requiredIslandBridges_;
    std::set<MapGenConnections::XY> islandBridgeReservations_;
    bool protectInlandShoreApproaches_ = false;
    enum class IslandRelief { Flat, LandCliffs, WaterCliffs };
    int draftingPrimaryIsland_ = 0;
    std::vector<IslandRelief> primaryIslandRelief_;
    std::vector<uint8_t> primaryIslandReliefCells_;
    std::set<MapGenConnections::XY> primaryIslandCornerTreads_;
    bool IsPrimaryIslandReliefReserved(int x, int y) const
    {
        if (primaryIslandReliefCells_.empty() || x < 0 || y < 0
            || x >= size_.workSide || y >= size_.workSide) return false;
        return primaryIslandReliefCells_[x + size_.workSide*y] != 0;
    }
    std::vector<uint8_t> islandSeaLanes_;
    // The farther mid-channel cells only constrain coastal plateau drafts.
    // Store their coordinates so each draft can set its locks directly.
    std::vector<MapGenConnections::XY> plateauSeaPassages_;
    // Keep selected water and land cells from the raw bay. Their native
    // images can change, but a new wet cliff island must still have banks.
    std::vector<MapGenConnections::XY> plannedIslandBayWater_;
    std::vector<MapGenConnections::XY> plannedIslandBayBanks_;
    int MainIslandMinimum() const;
    MapGenConnections::BridgeBankAreas MeasureBridgeBanks(const MapGenConnections::Snapshot& scene);
    void PlaceLowBridges();
    void RecheckLowWoodBridgeBenefits();
    bool NeedsHighwayCliffCrossing() const;
    void PlanHighwayRamps();
    bool FitHighwayElevationGrade(MapRegion* owner, int lowerRegion, MapGenConnections::XY upper, CellStruct downhill,
        const std::function<bool()>& fitsRoute);
    bool StageBridgeSupport(MapGenConnections::Snapshot& scene,
        const MapGenConnections::Placement& head, int length,
        const MapGenConnections::Audit* pendingWalls = nullptr, int gradeShift = 0,
        bool refitWall = false) const;
    std::vector<uint8_t> PendingWaterfallWallRoom(const MapGenConnections::Snapshot& scene) const;
    void ProtectEngineeredHighwayTerrain(const MapGenConnections::Snapshot& original,
        const MapGenConnections::Snapshot& formed);
    struct HighwayRelayLibrary;
    HighwayRelayLibrary PrepareHighwayRelays(const MapGenConnections::Snapshot& scene);
    struct HighwayBridgePlan {
        const MapGenConnections::Snapshot& terrain;
        const MapGenConnections::Snapshot& original;
        std::vector<MapGenHighways::HighwayRun> spans;
        const HighwayRelayLibrary* relays = nullptr;
    };
    struct HighwayGradeProof {
        std::optional<MapGenConnections::LandAccessWindow> window;
        bool usesWholeMap = false;
        bool includesScenicSpan = false;
        void Include(MapGenConnections::LandAccessWindow area) {
            if (!window) { window = area; return; }
            window->left = (std::min)(window->left,area.left);
            window->right = (std::max)(window->right,area.right);
            window->top = (std::min)(window->top,area.top);
            window->bottom = (std::max)(window->bottom,area.bottom);
        }
    };
    struct HighwayOpeningFit {
        std::optional<MapGenConnections::TerrainCells::Entries> patch;
        HighwayGradeProof proof;
    };
    using HighwayOpeningFits = std::map<std::tuple<MapGenConnections::XY,int,int>,HighwayOpeningFit>;
    HighwayOpeningFits TransferHighwayOpeningFits(const MapGenConnections::Snapshot& from,
        const MapGenConnections::Snapshot& to,const HighwayOpeningFits& fits) const;
    bool BuildDryCliffTerrace(const MapGenConnections::Snapshot& theater, bool alongX, int length,
        std::map<MapGenConnections::XY,MapGenConnections::Cell>& edits, int bridgeEnd = -1,
        const MapGenConnections::XY* bankOrigin = nullptr, int crestHalfWidth = 0,
        int bridgeHeadTile = -1, bool compactCrest = false, bool bridgeBothEnds = false,
        int gradeShift = 0) const;
    bool BuildDryHighwayRelayShelf(const MapGenConnections::Snapshot& scene,
        const std::array<MapGenConnections::Placement,2>& heads,
        const std::vector<MapGenConnections::XY>& crest,
        const std::set<MapGenConnections::XY>& deck,
        std::map<MapGenConnections::XY,MapGenConnections::Cell>& edits) const;
    bool StageHighwayDescent(const MapGenConnections::Snapshot& scene, MapGenConnections::XY upper,
        CellStruct downhill, int landingRows, MapGenConnections::Snapshot& graded, bool bridgeApproach = false,
        MapGenConnections::TerrainCells::Entries* routePatch = nullptr, HighwayGradeProof* gradeProof = nullptr) const;
    struct HighwayGradeFootprint {
        // Sorted coordinates relative to the upper road row. Heights are
        // relative to the lower landing, just as in the native slope kit.
        MapGenConnections::TerrainCells::Entries cells;
        std::vector<MapGenConnections::CliffReturnFootprint> returns;
        int lanes = 0, stagger = 0, treadOffset = 0, shoulderOffset = 0;
        int crestRows = 0;
    };
    using HighwayGradeFootprints = std::array<std::vector<HighwayGradeFootprint>,4>;
    std::shared_ptr<const HighwayGradeFootprints> SurveyHighwayGradeFootprints(const MapGenConnections::Snapshot& scene) const;
    struct HighwayGradeBase {
        MapGenConnections::Snapshot terrain;
        std::optional<MapGenConnections::Audit> proof;
    };
    // A descent may try several flank kits against exactly the same crop.
    // The base and its audit belong to that immutable source terrain.
    using HighwayGradeBases = std::map<std::array<int,4>,std::shared_ptr<HighwayGradeBase>>;
    struct HighwayGradeDraft {
        std::shared_ptr<HighwayGradeBase> source;
        MapGenConnections::Snapshot candidate;
        MapGenConnections::Audit after;
        std::set<int> cutDatums;
        std::vector<MapGenConnections::Placement> rampParts;
    };
    bool StageCliffDescentVariant(const MapGenConnections::Snapshot& scene, MapGenConnections::XY upper,
        CellStruct downhill, int landingRows, MapGenConnections::Snapshot& graded, bool bridgeApproach,
        MapGenConnections::TerrainCells::Entries* routePatch, int lanes, int stagger, int treadOffset = 0,
        int shoulderOffset = 0, int crestRows = 0, HighwayGradeProof* gradeProof = nullptr,
        HighwayGradeDraft* deferred = nullptr,
        const std::vector<MapGenConnections::ScenicBridgeSpan>* scenicSpans = nullptr,
        HighwayGradeBases* sharedBases = nullptr, bool planOrdinaryReturns = false) const;
    bool ClearHighwayCliffShoulders(const std::set<MapGenConnections::XY>& tread);
    enum class HighwayPlacementPass { Network, Reserved };
    struct RegionalContourPlan {
        MapGenConnections::TerrainCells::Entries frames;
        std::vector<MapGenConnections::Placement> pavedRampWings;
        // Complete native abutments on the frozen network. Deck overlays
        // and intermediate piers have no cliff ports and are not endpoints.
        std::vector<MapGenConnections::Placement> pavedBridgeHeads;
        std::vector<uint8_t> bridgeViewHeightLimits;
        bool surveyBridgeLandings = false;
    };
    const std::vector<uint8_t>* activeBridgeViewHeightLimits_ = nullptr;
    // Native fitters need to see the entire tentative river bank, cliff, or
    // bridge image. Keep those fits and their native seams in one private
    // pool until the finished regional terrain is ready for decoration.
    class RegionalLayoutDraft {
    public:
        explicit RegionalLayoutDraft(RandomMapGenerator& map);
        ~RegionalLayoutDraft();
        RegionalLayoutDraft(const RegionalLayoutDraft&) = delete;
        RegionalLayoutDraft& operator=(const RegionalLayoutDraft&) = delete;

        void SelectDraft(bool enabled);
        MapGenConnections::Snapshot CaptureSurfacePlan(bool includeRelief,
            const RegionalContourPlan* roads = nullptr) const;
        void PublishWaterForObserver();
        bool PrepareOrdinaryContours(RegionalContourPlan& contours, MapGenConnections::XY& conflict);
        void PublishTerrain();
        void Release(bool preserveRejectedTerrain = false);
        // Early highway wall frames can still be plain ground when walking
        // ramps select a position in this draft.
        std::set<MapGenConnections::XY> pendingRoadContourCells;
#if RMG_DEV || defined(RMG_RELEASE_TIMING)
        // Set only while recording the completed road fit.
        const RegionalContourPlan* timelineContourPreview = nullptr;
        bool buildingOrdinaryContours = false;
#endif

    private:
        RandomMapGenerator& map_;
        MapCell* const output_;
        std::vector<MapCell> scratch_;
    };
    RegionalLayoutDraft* regionalLayoutDraft_ = nullptr;
    MapGenConnections::Snapshot CaptureRegionalHighwayDraft(const RegionalContourPlan& contours) const;
    void FreezeRegionalHighwayPlan(RegionalContourPlan& contours);
    void RegisterFixedTerrain(const RegionalContourPlan* contourPlan = nullptr);
    bool IsFixedTerrainCell(int x, int y) const;
    bool FitsFixedTerrain(const MapCell& cell, int x, int y, int sub, int level,
        const MapGenConnections::Placement& image) const;
    void ReserveHighwayCliffFeet(const RegionalContourPlan& contours);
    void PublishRegionalContourFrames(const RegionalContourPlan& contours);
    bool PlaceHighways(HighwayPlacementPass pass = HighwayPlacementPass::Network,
                       RegionalContourPlan* contours = nullptr);
    void PlaceHighwayDamage();
    void JoinHighwayApproaches();
    void FinalizeHighwayLayout(const RegionalContourPlan* contours = nullptr);
    void PlanRegionalHighwayDepartures(RegionalContourPlan& contours, bool hasCliffs);
    void ExtendHighwayEnds();
    void PlanDecorativeHighwayExits(RegionalContourPlan& contours);
    void PlaceDecorativeHighwayBridges(RegionalContourPlan& contours);
    bool PlaceNextDecorativeHighwayBridge(std::set<int>& scenicIslands, RegionalContourPlan& contours);
    void JoinHighwayTrails();
    int PlaceWaterBridges(MapGenConnections::Snapshot& scene);
    void PlaceHighWoodBridges(bool withRoads = false, bool planBanks = true,
        const ElevatedBridgeHeads* selectedHeads = nullptr, bool required = false);
    int ElevatedBridgeBankRows() const;
    struct PlateauWaterContact {
        static constexpr int MinimumBankLength = 8;
        MapGenConnections::XY core, shore;
        int datum = 0;
        int river = -1, station = -1, bank = 0;
        int bendStation = -1;
        int intoX = 0, intoY = 0, lakeReach = 0, minimumLakeDepth = 2;
        int plateauAreaLimit = 0;
        std::vector<MapGenConnections::XY> dryCore;
        std::vector<MapGenConnections::XY> outline;
        struct RiverSection {
            int station = 0;
            MapGenConnections::XY center;
            int outward = 0, toBank = 0, toOpposite = 0;
        };
        std::vector<RiverSection> riverSections;
        int OverlapWith(const PlateauWaterContact& other) const {
            if (river < 0 || river != other.river || datum != other.datum
                || riverSections.empty() || other.riverSections.empty()) return 0;
            const int first = (std::max)(riverSections.front().station,other.riverSections.front().station);
            const int last = (std::min)(riverSections.back().station,other.riverSections.back().station);
            return (std::max)(0,last-first+1);
        }
        bool Opposes(const PlateauWaterContact& other) const {
            return bank != other.bank && OverlapWith(other) >= MinimumBankLength;
        }
        std::set<MapGenConnections::XY> channelArea;
        struct BankReach {
            std::vector<RiverSection> sections;
            std::set<MapGenConnections::XY> channel;
        };
        std::vector<BankReach> additionalBanks;
        MapGenConnections::XY lakeSeed;
        std::vector<MapGenConnections::XY> bankEdges;
        // Start of the five-cell native wall reserved for a bridgehead.
        MapGenConnections::XY bridgeWall{-1, -1};
        std::vector<MapGenConnections::XY> lakeWater;
        std::vector<MapGenConnections::XY> reclaimedWater;
        std::vector<MapGenConnections::Placement> wall;
        struct Edit {
            MapGenConnections::XY at;
            MapGenConnections::Cell original, result;
        };
        struct RiverJunction {
            MapGenConnections::Placement piece;
            int wetPort = -1;
            MapGenConnections::Placement retainedShore{0,0,-1,0,false};
            MapGenConnections::Port shoreEnd;
            std::vector<Edit> shoreEdits;
            // Shared back cliffs can stop an ordinary shore, but only a
            // transition with its own shore port fixes the adjoining image.
            bool hasShorePort = false;
        };
        // Ordered upstream to downstream. The other cliff port points into
        // the dry return. Shared back corners have no explicit shore port.
        std::array<RiverJunction, 2> riverJunctions{};
        bool HasRiverJunctions() const { return riverJunctions[0].wetPort >= 0; }
        bool AwaitsRiverContour() const { return HasRiverJunctions() && wall.empty(); }
        // Ordered native steps around the waterward part of the contour.
        // An inland-only refit must reconnect these same two end ports.
        std::vector<std::pair<MapGenConnections::Placement, int>> waterwardArc;
        // The landward plateau is a height plan for ordinary cliff placement.
        std::vector<MapGenConnections::XY> dryGrade;
        int bankSpan = 0;
        int maximumBankSpan = 0; // Positive only for a traced river course.
        std::vector<MapGenConnections::Placement> ordinaryWall;
        std::vector<MapGenConnections::XY> mergedGround;
        int fusionWidth = 0;
        // A dry plateau proposed together with the retained shore arc.
        std::vector<MapGenConnections::XY> plannedInland;
        MapGenConnections::XY inlandCore{};
        std::vector<Edit> edits;
    };
    bool RefitPlateauWaterContact(const PlateauCandidate& core, const std::vector<std::pair<MapCell*, int>>& levels,
        size_t contactIndex);
    struct PlateauFusionReplay {
        std::vector<PlateauWaterContact::Edit> terrainEdits;
        std::vector<PlateauWaterContact> contacts;
    };
    enum class PlateauWaterContactPass { FixAnchors, CloseContours };
    bool IsRiverJunctionFrame(MapGenConnections::XY at, int tile, int sub) const;
    void PrepareWetCliffHandoff();
    std::optional<MapGenConnections::XY> StagePlateauWaterContactFootprints(MapGenConnections::Snapshot& scene) const;
    bool MaterializePlateauWaterContacts(PlateauFusionReplay* replay = nullptr,
        PlateauWaterContactPass pass = PlateauWaterContactPass::CloseContours,
        RegionalContourPlan* contours = nullptr);
    void FitContactRampShoulders(MapGenConnections::Snapshot& scene, const std::vector<PlateauWaterContact>& contacts) const;
    bool PlateauWaterContactsIntact(const MapGenConnections::Snapshot& scene, const char* phase=nullptr,
                                    MapGenConnections::XY* failed=nullptr) const;
    // Shared flood result for drafts with identical wet coordinates and
    // levels. The current draft still has to prove its native fall images.
    struct RiverFallFlow { bool connected; size_t middleCells; };
    bool WaterLandformsIntact(const MapGenConnections::Snapshot& scene,
                             std::optional<MapGenConnections::Audit>* sceneAudit = nullptr,
                             std::map<int,std::vector<int>>* waterComponents = nullptr,
                             const std::vector<MapGenConnections::Placement>* wallImages = nullptr,
                             std::optional<RiverFallFlow>* knownWaterfallFlow = nullptr) const;
    int BuildPlateauWaterContacts(int quota, unsigned seed, const std::vector<PlateauCandidate>& candidates,
        bool allowBentBanks = true, int plateauAreaLimit = 0,
        const std::vector<MapGenConnections::XY>& reservedDry = {});
    bool IsPlateauWaterContactCell(int x, int y) const;
    bool IsPendingPlateauWaterFootprint(int x, int y) const;
    bool IsReservedWaterfallApron(int x, int y) const;
    bool IsPendingPlateauWaterPathBlocked(int x, int y) const;
    void ReservePlateauWaterContactFootprint(const PlateauWaterContact& contact);
    int PlateauWaterContactDatumLimit(int x, int y) const;
    enum class BridgeBankMode { Wood, Highway };
    bool PlanWaterBridgeBanks(bool withRoads, BridgeBankMode mode = BridgeBankMode::Wood);
    void PlaceWaterCliffs(bool islandsOnly = false);
    struct PrimaryIslandDraft {
        MapGenConnections::Snapshot coast;
        MapGenConnections::TerrainCells::Entries edits;
        MapGenConnections::XY center{};
        int island = 0;
        IslandRelief relief = IslandRelief::Flat;
        int exits = 0;
        size_t upperCells = 0;
    };
    using PrimaryIslandApproval =
        std::function<bool(const PrimaryIslandDraft&, const MapGenConnections::Snapshot*)>;
    uint32_t PrimaryIslandReliefSeed() const;
    bool PlanPrimaryIslandRelief(bool allowSmallerStartingAreas = false);
    struct IslandRampCoast;
    struct StartingIslandSpacing { double minimum; int playersPerGroup; };
    PrimaryIslandDraft DraftPrimaryIslandRelief(const MapGenConnections::Snapshot& original,
        const std::vector<std::vector<MapGenConnections::Placement>>& shoreRings,
        int island, int players, IslandRelief relief, uint32_t seed, int partnerLand, bool preferDesignedCoast,
        const std::vector<IslandRampCoast>& rampCoasts, StartingIslandSpacing spacing,
        const PrimaryIslandApproval& accept = {});
    bool FitsPrimaryIslandStarts(const MapGenConnections::Snapshot& scene, int island, int players,
        IslandRelief relief, int minimumLand, const std::vector<MapGenConnections::XY>* raisedCells = nullptr);
    bool RefitDryTerraceShore(const MapGenConnections::Snapshot& coast, MapGenConnections::Snapshot& draft,
        const std::vector<MapGenConnections::Placement>& displaced, int island, unsigned seed) const;
    bool FitNativeStartingIsland(const MapGenConnections::Snapshot& canvas, int island, int players,
        IslandRelief relief, int minimumFloor, int minimumLand, MapGenConnections::XY center, unsigned seed,
        StartingIslandSpacing spacing,
        const std::function<bool(const MapGenConnections::Snapshot&, bool needsAudit)>& accept);
    void ReservePrimaryIslandRelief(const PrimaryIslandDraft& draft, const MapGenConnections::Snapshot& placed);
    std::set<MapGenConnections::XY> PrimaryIslandCornerRelief(const MapGenConnections::Snapshot& placed,
        const PrimaryIslandDraft& draft) const;
    struct PrimaryIslandRampSite { MapGenConnections::XY crest; int direction, width; };
    struct IslandRampCoast {
        int slope, treadLanes;
        MapGenConnections::XY crest;
        std::vector<MapGenConnections::Port> wall;
        MapGenConnections::TerrainCells::Entries cells;
    };
    std::vector<IslandRampCoast> LakeCliffIslandRampCoasts(const MapGenConnections::Snapshot& catalogue) const;
    MapGenConnections::Snapshot StagePrimaryIslandContour(const MapGenConnections::Snapshot& ground,
        const std::vector<uint8_t>& crest, const std::vector<PrimaryIslandRampSite>& ramps, int island, bool wet,
        const std::vector<IslandRampCoast>& rampCoasts, std::set<MapGenConnections::XY>& fittedApron,
        int cornerChoice = 0, std::set<std::pair<MapGenConnections::XY,int>>* blockedWetMouths = nullptr) const;
    MapGenConnections::Snapshot StageCliffHeightfield(const MapGenConnections::Snapshot& original,
        const std::vector<std::pair<MapCell*,int>>& heights, int island,
        const std::set<MapGenConnections::XY>* editable = nullptr);
    struct PrimaryIslandRampLayout {
        int count = 0, treadLanes = 0;
        unsigned directions = 0;
        bool spread = false;

        bool MeetsWidth() const { return count >= 2 && 2*treadLanes >= 3*count; }
        bool MeetsDistribution() const { return spread && (directions & (directions-1)) != 0; }
    };
    PrimaryIslandRampLayout MeasurePrimaryIslandRamps(const MapGenConnections::Snapshot& scene, int island,
        bool committedCrest = false, const std::vector<MapGenConnections::XY>* proposedStarts = nullptr,
        std::set<MapGenConnections::XY>* retainedCrestRoutes = nullptr) const;
    int CountPrimaryIslandRamps(const MapGenConnections::Snapshot& scene, int island) const
    {
        return MeasurePrimaryIslandRamps(scene,island).count;
    }
    int FitPrimaryIslandRamps(const MapGenConnections::Snapshot& lowIsland,
        MapGenConnections::Snapshot& draft, int island, int target, bool wetCoast, bool preferBacks) const;
    bool StagePrimaryIslandWetCoast(const MapGenConnections::Snapshot& coast,
        MapGenConnections::Snapshot& draft, int island, unsigned seed,
        const std::set<MapGenConnections::XY>& fittedApron, bool& retryWithDifferentSeed, bool mixed) const;
    enum class NativeIslandPass { Standard, LargeLake };
    int PlaceNativeIslands(int quota, bool raised, bool standingWaterOnly = false,
                           NativeIslandPass pass = NativeIslandPass::Standard);
    enum class CoastalContactPass { Complete, PlanRiverJunctions };
    // The explicit island anchor is also used by the frozen legacy replay.
    int BuildCoastalCliffs(int quota,int islandX=-1,int islandY=-1,int islandMinimumLand=100,const MapGenConnections::Snapshot* beforeIsland=nullptr,const MapGenConnections::Placement* bridgeAnchor=nullptr, PlateauWaterContact* contact=nullptr,
        MapGenConnections::Snapshot* bridgeDraft=nullptr, const MapGenConnections::Snapshot* contactBase=nullptr,
        bool* reachedWholeMapProof=nullptr, const MapGenConnections::Audit* sharedAudit=nullptr,
        const std::vector<PlateauWaterContact>* precedingBanks=nullptr,
        CoastalContactPass contactPass=CoastalContactPass::Complete);
    int RepairCoastalContacts(const MapGenConnections::Snapshot* originalShore=nullptr);
    int RefineWaterCliffTiles();
    enum class InlandWaterLayout { RiverBudget, LegacyHighWater };
    void GenerateHighDensityWater(int water, bool allowWaterfalls);
    bool GenerateBroadLake(int targetWater, bool enclosed, uint32_t seed);
    void RecordRiverShores(InlandWaterLayout layout);
    bool GenerateCoastalSea(int targetWater, InlandWaterLayout layout = InlandWaterLayout::RiverBudget);
    int CountInlandWetCells() const;
    int CountLandMasses(int minimumArea=0) const;
    bool BuildBridgeApproachRoad(CellStruct landing,int dx,int dy);
    std::vector<MapGenRoads::BridgeLanding> RoadBridgeLandings(bool includePaved = false) const;
    bool TerrainViewBlocked(int x, int y, int level) const;
    bool BridgeSpanVisible(int x, int y, int dx, int dy, int length, int level,
        const MapGenConnections::Snapshot* plannedTerrain = nullptr) const;
    bool IsHighWoodBridgeClearance(int x,int y) const;
    bool IsHighBridgeObjectClearance(int x, int y) const;
    bool IsWoodBridgeLanding(int x, int y) const;
    void ProtectWoodBridgeLandings();
    int BridgeWalkLevel(const MapCell* cell) const;
    bool FinalizeRegionConnections(bool allowRampRollback = true, MapGenConnections::Audit* rejected = nullptr);
    bool BridgeGroundWalkable(const MapCell* cell);
    bool IsCliffBackCovered(const MapCell* cell) const;
    template<typename SurfaceLookup>
    bool IsCliffBackCovered(const MapCell* cell, const SurfaceLookup& cellAt) const;
    bool BridgeGroundLinked(const MapCell* a,const MapCell* b);
    int BridgeLandDistance(int x, int y, int dx, int dy, int length, int distanceLimit = -1);
    bool BridgeSavesTravel(int x, int y, int dx, int dy, int length);
    bool BridgeEndsOnLand(int x,int y,int dx,int dy,int length);
    template<typename SurfaceLookup>
    bool BridgeEndsOnLand(int x,int y,int dx,int dy,int length,const SurfaceLookup& cellAt,
        const StartingAreaPlan* starts = nullptr);

    // ????(??? / ??):????????????????
    //
    // ?????:?????/???????????????????????
    // ???;??????????????????,??????????
    // ????????? pass:??????(???,?????)?????,
    // ??????????????????????????????
    void ConnectRegions();
    int DecorativeLandformQuota() const;
    MapGenConnections::Issue AddDecorativeTerrain();
    struct DecorativeTerrainSearch;
    bool PlaceDecorativeTerrain(int x, int y, int kind, uint32_t seed,
                                int minimumLand = 4, bool requireNarrow = false, DecorativeTerrainSearch* cache = nullptr,
                                bool playableLakeIsland = false);
    bool TryDecorativeTerrain(int x,int y,int kind,uint32_t seed,int minimumLand,bool requireNarrow);
    enum class ShoreStyleSearch { LocalPaths, NativeExamples, CrowdedCoastExamples, DirectionLimit };
    void RefineConnectedTiles(bool shore,bool placeLandmarks=true,int naturalShoreCode=0,bool varyShoreline=false,
        bool regionWindows=false, ShoreStyleSearch shoreSearch=ShoreStyleSearch::LocalPaths);
    void RepairWaterfallCliffSides();
    void MergeNarrowCliffGaps();
    void EnsureShoreBeach();
    void EnsureShoreBeach(const std::map<MapGenConnections::XY, int>& beach, MapGenConnections::Snapshot* scene=nullptr);
    struct RiverOutlet {
        MapGenConnections::XY at{-1, -1};
        bool lake = false;
        std::vector<MapGenConnections::XY> lakeCells;
    };
    struct RiverCourse {
        std::vector<MapGenConnections::XY> stations;
        RiverOutlet outlet;
        MapGenConnections::XY bridgeReach{-1, -1};
        bool islandSource = false;
    };
    struct RiverFallSite {
        int x, y, width, family;
        uint32_t rank = 0;
    };
    struct RiverFallPlan {
        int low = 0;
        MapGenConnections::XY inlet, outlet;
        std::vector<MapGenConnections::XY> upstream, raised;
        std::vector<MapGenConnections::XY> bearing;
    };
    struct RiverFallDivider {
        int offset, width;
    };
    struct RiverFallWitness {
        RiverFallSite upper, lower;
        MapGenConnections::XY upperInlet, upperOutlet, lowerInlet, lowerOutlet;
        int low = -1;
        RiverFallDivider upperDivider{}, lowerDivider{};
    };
    RiverFallFlow MeasureRiverFallFlow(const MapGenConnections::Snapshot& scene) const;
    bool RiverFallChainIntact(const MapGenConnections::Snapshot& scene, const char* phase=nullptr,
                            std::optional<RiverFallFlow>* knownFlow = nullptr) const;
    bool PlanRiverFall(const RiverFallSite& site, RiverFallPlan& plan,
        const RiverCourse* course = nullptr, bool longReach = false);
    void ExtendRiverFallHighland(const RiverFallSite& site, RiverFallPlan& plan,
        const RiverCourse* course, uint32_t salt, const RiverFallSite* lowerSite = nullptr,
        RiverFallPlan* lowerPlan = nullptr);
    void ProtectRiverFallHighland(const RiverFallPlan& plan);
    void PrepareRiverFallCliffFeet(const RiverFallSite& site, int datum,
        std::set<MapGenConnections::XY>& cliffBeds);
    bool BuildRiverFallChain(const RiverFallSite& upper, const RiverFallSite& lower, uint32_t salt,
        bool longReach = false, const RiverCourse* course = nullptr);
    bool IsRiverFallWater(const MapCell* cell) const;
    int AddRiverWaterfalls();
    static constexpr int MaxRiverFallWidth = 24;
    RiverFallDivider PlanRiverFallDivider(const RiverFallSite& site) const;
    bool BuildRiverFallMouth(const RiverFallSite& site, int low, RiverFallDivider* placedDivider = nullptr);
    bool BuildWaterfallMouth(int x, int y, int family, int interior, int low, int genCode,
        RiverFallDivider divider = {0, 0});
    bool RampSharesPlane(int x,int y,int level,int dx,int dy) const;
    enum class BasinVariant { SmallDecoration, Dry, Wet };
    enum class PlateauBasinPass { PlanWater, Decoration };
    void PlacePlateauBasins(PlateauBasinPass pass);
    bool PlanWetPlateauBasin(MapGenConnections::Snapshot& original,
        MapGenConnections::XY center,int room,int area,uint32_t seed,
        MapGenConnections::TerrainCells::Entries& footprint);
    void PublishPlannedPlateauBasins();
    bool GrowConnectedMicro(int x, int y, int kind, uint32_t seed, int minimumLand, bool requireNarrow,
                            DecorativeTerrainSearch* cache = nullptr, bool playableLakeIsland = false,
                            MapGenConnections::Snapshot* islandDraft = nullptr,
                            BasinVariant basinVariant = BasinVariant::SmallDecoration);
    bool ReconnectMicroCliffs(int left,int top,int width,int height,int low,bool pit,size_t firstStamp);
    int VaryRiverbankCliffs();
    int PlaceRiverbankRamps();

    // ?????:ConnectRegions ??? ?200 ??????,?????????
    // ?????????;???????????????????,?????
    // ????????????? StraightRampAt,?????????????
    void EnsurePlateauReachability();

    // ????????(StraightRampAt ?????? BuildCliffPlateaus ???
    // ????????,???????????????):
    //   RampCorridorFits     t?[-half,half] × n?[-2,6] ??????;
    //   RampBuilderBlockRect ?? Builder4..7 ????????(??????)?
    bool RampCorridorFits(int hx, int hy, int nx, int ny, int half,
                          int highLevel, int ownerId, int targetId,
                          bool requireRegionMarks,
                          const std::vector<int>* projectedLevels = nullptr) const;
    void RampBuilderBlockRect(int hx, int hy, int nx, int ny, int half,
                              int& bx, int& by, int& bw, int& bh) const;
    bool RampHighlandConnected(const std::vector<MapCell*>& required) const;
    std::vector<std::pair<MapCell*,int>> DryRampBankSupport(const std::vector<MapCell*>& grade,
        int high, int ownerId, int targetId);
    bool FitDryRampFootprint(const std::vector<MapCell*>& grade, int high,
        std::vector<MapGenConnections::XY>* landings = nullptr) const;
    struct DryRampRimPlan {
        MapGenConnections::TerrainCells::Entries returns;
    };
    bool PlanDryRampRim(const MapGenConnections::Snapshot& catalogue,
        const std::vector<MapGenConnections::Placement>& wings, const std::vector<MapCell*>& grade,
        MapGenConnections::XY crest, int datum, DryRampRimPlan& plan);
    bool FinishDryRampTread(const std::vector<MapCell*>& grade, int high, int x, int y,
        const std::function<bool()>& fitsRoute, std::vector<MapGenConnections::XY>& landings, bool bankAlreadyProved = false,
        std::vector<MapGenConnections::Placement>* approvedWalls = nullptr, DryRampRimPlan* rim = nullptr);
    bool DryRampTerminalsFit(const MapGenConnections::Snapshot& catalogue,
        const std::vector<MapGenConnections::Placement>& flanks,
        std::vector<MapGenConnections::Placement>* approaches = nullptr,
        std::vector<MapGenConnections::Placement>* mates = nullptr,
        const MapGenConnections::Placement* firstMate = nullptr) const;
    bool FitNativeDryRamp(MapRegion* owner, int targetId, MapGenConnections::XY crest,
        MapGenConnections::XY origin, const std::vector<MapGenConnections::Placement>& flanks,
        const std::vector<MapGenConnections::Frame>& tread, bool preview, bool extendBank,
        const std::function<bool()>& fitsRoute, bool highwayPreview = false);
    bool RampBuilderBorderFits(int x, int y, int w, int h, int high, int low,
                               const std::vector<int>* projectedLevels = nullptr) const;

    // ????:????????????? 4,????????
    // ??:????????,??????????????,????
    // MakeRegions ????????(????,????????)?
    void RoughenCliffEdges();

    // ????:?**???**(Level)????????,?????????
    //
    // ????? Level:???????????????,?????????
    // ??,?????????????????????,???? tile,
    // ????????/???????
    void SmoothCliffShape(const std::vector<MapCell*>* window = nullptr);
    void VaryCliffRuns();
    enum class CliffContourPass { Vary, Repair, CornerRepeats, RegionExamples, Finish, CliffDirection };
    int RefineCliffContours(CliffContourPass pass);
    int RefineCliffContours(bool repairOnly = false);
    void FinishNativeStraightStrips();
    bool FinishIslandShoreStrips(MapGenConnections::Snapshot& scene) const;
    int RefineCliffContours(MapGenConnections::Snapshot& scene, MapGenConnections::Audit& audit, CliffContourPass pass,
                            const std::function<bool(const MapGenConnections::Snapshot&)>& accepts = {},
                            bool groupCliffAudits = false, bool proveMapWater = true) const;
    bool CloseNativeCoastStyle(const MapGenConnections::Snapshot& original, MapGenConnections::Snapshot& candidate,
        int& coastBudget, const std::set<MapGenConnections::XY>* newWater = nullptr) const;
    bool PlateauWidthFits(const std::vector<std::pair<MapCell*, int>>& proposed,
        std::vector<MapCell*>* unsupported = nullptr) const;
    bool CliffLayoutFits(const std::vector<std::pair<MapCell*, int>>& proposed,
                         bool requireExit = false) const;
    bool RepairCliffLayout(std::vector<std::pair<MapCell*, int>>& proposed) const;
    bool PreservesRampSupportGrade(const MapCell* cell,int level) const;
    void RepairCliffHeightfield(const std::vector<MapCell*>* window = nullptr);

    // ????:? slot ? footprint ??????(???? / ?? / ???)?
    bool CliffFootprintFits(const MapCell* anchor, int slot, int baseLevel = -1, bool protectRoadGuide = true) const;
    int CliffSingleSlot(int slot, int subCell = 0) const;
    int CliffPairSlot(int slot) const;
    // Returns the footprint z for a populated CliffSet subcell; -1 for invalid.
    int CliffSubCellZ(int slot, int subCell) const;
    int RegionViewHeightLimit(int x, int y) const;
    int CoastalCliffLevelLimit(int x, int y) const;
    // Dry height-field passes can share water and waterfall lookups while
    // their own proposals change height. The index lives only for that pass.
    class CoastalCliffSurvey {
    public:
        explicit CoastalCliffSurvey(const RandomMapGenerator& map);
        ~CoastalCliffSurvey();
        CoastalCliffSurvey(const CoastalCliffSurvey&) = delete;
        CoastalCliffSurvey& operator=(const CoastalCliffSurvey&) = delete;
        int WetLevelLimit(int x, int y);
        bool HasFallNearby(int x, int y, int radius);
        void InvalidateWetLevels() { wetLevels_.reset(); wetLimits_.clear(); }
    private:
        using Counts = std::vector<uint32_t>;
        bool AnyInWindow(const Counts& counts, int x, int y, int radius) const;
        int MinimumWetLevel(int x, int y, int radius);
        const RandomMapGenerator& map_;
        CoastalCliffSurvey* previous_;
        std::optional<std::vector<std::pair<int, Counts>>> wetLevels_;
        std::optional<Counts> fallingWater_;
        std::vector<int8_t> wetLimits_;
    };
    mutable CoastalCliffSurvey* coastalCliffSurvey_ = nullptr;

    // ????:???????/?????????,??????
    void ResolveTerrainSeams();

    // ???????(???? MapGenTerrainShape.cpp ? #if 0 ??????)?
    // ??:??????????????????????????,?????
    // ?????????,??????????????????**??**???

    // MapClass::GetMoveError (0x56d230) - the movement cost of a cell for one
    // MovementZone: MovementZones[zone][LevelAndPassability[idx].ZoneArrayIndex],
    // with idx clamped into the map's valid range. The bridge case (the last
    // argument true) is not reachable from the generator.
    int GetMoveError(CellStruct coords, int movementZone) const;

    // sub_56C510 (0x56c510 - 0x56cb8d) - the movement-zone rebuild: resets the
    // five MovementZones tables, flood-fills a zone number into every cell
    // (sub_56CB90), then merges touching zones through MapClass::ZoneConnections
    // / sub_56CB90's recording object and writes each cell's ZoneArrayIndex.
    // The return value is the index the reference zone's cost table starts at.
    int RebuildMoveZones();

    // sub_56CB90 (0x56cb90 - 0x56cfff) - the recursive scanline fill. `row`
    // points at one cell of levelAndPassability_ (four bytes per cell: [0]
    // passability-then-zone number, [1] level, [2..3] ZoneArrayIndex). Every cell
    // of the run is stamped with `zone` and every border with another zone is
    // recorded in zoneConnections_. `out` receives how many cells this call
    // covered; the return value is the run length the caller accumulates.
    int FillZoneFromRow(uint8_t* row, int zone, int* out);

    // One zoneConnections_ push: record that `zone` and `other` touch. The
    // vanilla skips the write when the pair is already present.
    void RecordZonePair(int zone, int other);

    // Roll the engine-global options the dialog handler produces before
    // generation starts (see GlobalMapOptions). `seed` is the global
    // Randomizer's seed - GetTickCount() by default, or the value the game
    // logged as "Seed is %08x" to reproduce a specific run.
    GlobalMapOptions RollGlobalOptions(uint32_t seed);

    // The "RMG: Creating starting points" stage (0x598e9e - 0x598ebe): a retry
    // loop over its two steps, run until both answer true.
    struct StartingAreaPlan {
        std::vector<MapGenConnections::XY> anchors;
        std::vector<std::vector<MapGenConnections::XY>> areas;
        std::vector<uint8_t> mask;
        std::vector<uint8_t> teams;
    };
    void PlanStartingDistribution(uint32_t seed);
    std::vector<MapGenConnections::XY> MatchStartingTargets(
        const std::vector<MapGenConnections::XY>& locations) const;
    std::vector<size_t> MatchStartingTargetIndices(const std::vector<MapGenConnections::XY>& locations) const;
    std::vector<uint8_t> SpatialStartingTeams(const std::vector<MapGenConnections::XY>& locations) const;
    bool NeedsTeamConnections() const;
    StartingAreaPlan DraftStartingAreas(const MapGenConnections::Snapshot& scene,
        const std::vector<int>& slots = {}, const std::vector<IslandRelief>& relief = {},
        const std::set<MapGenConnections::XY>* preferredCenters = nullptr,
        const std::vector<MapGenConnections::XY>* raisedCells = nullptr, bool requireCrest = true);
    StartingAreaPlan FitStartingAreas(const MapGenConnections::Snapshot& scene, bool allowSmallerStartingAreas);
    void CommitStartingAreas(StartingAreaPlan plan, const MapGenConnections::Snapshot& scene);
    void CreateStartingPoints(const MapGenConnections::Snapshot* proposedTerrain = nullptr,
        bool allowSmallerStartingAreas = false);
    void PreferRaisedStartingPoints();

    // ???????:????????????????"???+???+????"
    // ??,????????????????????? CreateHills?
    void EnsureStartingPointsConnected();

    // [port-only] EnsureStartingPointsConnected ??????,??
    // Continent(1)/Inland(3)/Mountainous(4) ????????????????:
    // ??????,???????????(SlopeIndex ? 0),??????
    // ???/?????????????????????(??/??),??
    // ???????????????? true;???????????????
    // ?? false,????????????????
    bool RelocateStartingPointsLandConnected(int players);

    // [port-only] EnsureStartingPointsConnected ?????(TeamContinent)???,
    // ?? RmLandType::TeamContinent(2) ???????**????????**?????
    // ??????,??????:?????????????????(?????
    // ???????);???????????(?? kCoastalSteps ???????
    // ??)?????????? + ????????????????????????
    // ???? 4 ?????,????????????????(?????????
    // ??????????)?? false,????????????????
    bool RelocateStartingPointsTwoIslands(int players);

    // [port-only] EnsureStartingPointsConnected ???(Archipelago)????
    // ??:???? -- ??????????????,??????????
    // ????????,???**????**???(????????????
    // ??)?**?????**,???????/????????????????
    // ????(??? + ??? + 6x6 ???? + ???? + ?? 4 ?),??
    // ??????????,????????????????????? false
    // ???????
    bool RelocateStartingPointsOneIslandEach(int players);

    // [port-only] True when no ramp tile, impassable cliff facade or cell whose
    // Level differs by 2+ lies within `radius` orthogonal steps of `anchor`.
    // Keeps a starting point (and its build-out area) a flat distance away
    // from cliffs; both start-point relocation paths share this test.
    bool IsCliffClearAround(CellStruct anchor, int radius);

    // [port-only] Walkable-land step count from every walkable cell to the open
    // sea, indexed by work index (x + workSide * y). Sea cells are 0, land cells
    // that touch the sea are 1, -1 marks a cell the shore cannot be walked to
    // from. Only the water body connected to the map rim counts as sea, so
    // land-locked lakes and rivers are excluded. Keeps continent starting
    // points within kCoastalSteps of the coast.
    std::vector<int> BuildCoastalDistance();

    // Plan neutral technology after starts and before ore and relief.
    void AddTechBuildings();

    // Place ore and gem fields using the current regions and starting points.
    void AddTiberium(const std::set<MapGenConnections::XY>* travelRoutes = nullptr);
    void PaintMineralGround(const std::map<MapGenConnections::XY, int>& shoreBeach = {});

    // Called by the generation flow after the last consumer of the region plan.
    void FinishRegionPlanning();

    // Completed-field placement; pillars require an interior ore neighbourhood.
    void PrepareRiverShoreStyle();
    bool VaryNaturalShore(int genCode);
    void CreateDirtRoads();
    bool IsDirtRoadTile(const MapCell* cell) const;
    void ConnectDirtRoadNetwork(bool grow=true);
    struct TrailCellBackup { MapCell cell; uint8_t protection; };
    using TrailJournal = std::map<MapGenConnections::XY, TrailCellBackup>;
    bool BuildDirtTrail(CellStruct start,CellStruct finish,CellStruct via={-1,-1},
                        int startDir=-1,int startLevel=-1,int finishDir=-1,int finishLevel=-1,
                        TrailJournal* journal=nullptr);

    // The "RMG: Creating hills" stage (0x599171 - 0x599214): sub_5A35F0's six
    // step sequence. No land-type gate. The stage body is in place; all six
    // steps are still stubs - see MapGenHills.cpp.
    MapGenConnections::Issue PlanLandStructure(bool includeOrganicRelief = true);

    // The "RMG: Creating LATs, rocks etc" stage (0x599215 - 0x599353): four
    // calls plus one inline loop. No land-type gate. The stage body is in
    // place; every step is still a stub - see MapGenLAT.cpp.

    // The "RMG: Cleanup" stage (0x5993A5 - 0x59944C): releases the work array,
    // every region object and the per-cell attribute arrays, and resets the
    // region-id counter. No cell, tile or RNG is touched; see MapGenCleanup.cpp.
    void Cleanup();

    // The "RMG: Compute Radar Image" stage (0x599451 - 0x599477): rebuilds the
    // client's radar / display state for the finished map - no cell, tile, overlay
    // or RNG is touched. A documented no-op in the port (no MouseClass / radar);
    // see MapGenRadar.cpp.
    void ComputeRadarImage();

    // Writes the frame above as a PNG. The command-line tool's --radar option is
    // the only caller; false when the frame is empty or GDI+ fails.
    bool SaveRadarPreview(const wchar_t* path) const;

    // The last stage, "RMG: Done" (0x59947E - 0x59951A): the 100% progress tick,
    // the "RMG: Done" banner and the teardown of the local progress bar. The port
    // has a UI instead of a dialog, so it is implemented as the local path: the
    // 100% tick, then the slot reset plus the sink detach; see MapGenDone.cpp.
    MapGenConnections::Audit Done(std::vector<MapGenConnections::Issue> planIssues = {});

    // ---- the output side ---------------------------------------------------
    // Writes the finished map as a ".map" in the format the engine itself saves
    // through MapClass's writer (sub_4AD7E0 @ 0x4AD7E0) - IsoMapPack5 from the
    // cells, OverlayPack / OverlayDataPack from their overlays, plus the object
    // ledgers. This is not a vanilla stage; see MapGenMapFile.cpp for the format
    // and for how each part was verified against a shipped map.
    bool SaveMapFile(const wchar_t* path, const MapExportParameters* parameters = nullptr);

    // ??????:.map/.yrm?radar_preview.png ? rmg_diag.log ??????
    // ???????"???????????";??? exe ?????,???
    // ?"??."????????????????????????????
    void SetOutputDir(const std::wstring& dir);
    const std::wstring& GetOutputDir() const;

    // [port-only diagnostic] Write a FA2-readable ".map" snapshot of the map in
    // its current state to Mapoutput, named "<YYYYMMDD_HHMMSS>_<stageName>.map".
    // Call it right after a pipeline step to diff that step in the editor; the
    // packed sections are the real compressed ones (SaveMapFile does the write).
    void SaveStageSnapshot(const char* stageName);

    // [TEMP DIAG] Shore bare-contact investigation. Writes one ASCII line to
    // Mapoutput\rmg_diag.log. Remove the whole diagnostic once located.
    //
    // [FA2sp] Default OFF. Under the editor extension these calls used to hit
    // GetModuleFileNameW + CreateDirectoryW + fopen on every one of the 100+
    // call sites, which is slow and drops rmg_diag.log next to FinalAlert.
    // Set true only when reproducing a generation bug.
    static bool s_bDiagLogEnabled;
    static int s_connectionCheckFailures; // Opt-in native QA differential checks.
    friend void MapGenDiag::Write(const char* format, ...);

    // Step 1 of that stage - sub_594B50 (0x594B50). Picks the regions the
    // starting points sit in; see MapGenStartpoint.cpp for the phases.
    bool SelectStartingPointRegions();

    // sub_594420 - flood one region out of `seedCell`: stamps the region id into
    // the work marks, grows the cell list, and only takes a neighbour whose
    // move error for `movementZone` still equals `referenceError`.
    void SeedRegionFromCell(MapCell* seedCell, int movementZone, int referenceError);

    // ??????????:false=??????(??????????????);
    // true=?????????(Passability=0),????????????????
    // ?????????????????,SelectStartingPointRegions ???????
    bool startpointRelaxedMove_ = false;

    // sub_594870 - stamp the starting-point cells of one region: picks up to
    // `region->startingPoints` candidates by random 6x6 sampling, records the
    // chosen ones in waypoints_ / startingPoints_ (see the ledger members) and
    // marks their cells with CellFlags bit 4. The leftovers stay on the region.
    // The vanilla writes ScenarioClass instead; see StartingPointRecord.
    void StampStartingPointCells(MapRegion* region, int offset);

    // sub_594F40 - which of sub_594870's candidates become starting points:
    // `2 * region->startingPoints` of them (see the note in MapGenStartpoint.cpp
    // for the two globals the formula reads), spread out by the farthest-point
    // rule. No RNG.
    std::vector<CellStruct> ChooseStartingPointCells(
            const MapRegion* region,
            const std::vector<CellStruct>& candidates);

    // The foundation fit test of sub_595400's inner loop (0x595548 - 0x5955e5):
    // every cell of the W x H rectangle at `base` must carry no object, a
    // placeholder tile, the anchor's Level, no Rock floor, a usable-area
    // position and a clear work byte +69.
    bool FoundationFitsAt(CellStruct base, int level, int width, int height, int offshoreIsland = 0,
        const std::set<MapGenConnections::XY>* bridgeRelayFloor = nullptr);

    // Route B placement: append the building to structures_ and stamp every
    // cell of its W x H foundation with AltCellFlags_ContainsBuilding - the
    // stand-in for the object chain vanilla's Unlimbo fills on EVERY foundation
    // cell.
    void RecordPlacedBuilding(CellStruct base, const char* typeName,
                              int width, int height);

    // ---- Creating hills (sub_5A35F0) - all still stubs, see MapGenHills.cpp ----
    // Step 1 sub_5A33F0: for every shore / cliff-family tile, mark the first
    // placeholder neighbour (+) and seed the shore ones' height field with 0.5.
    void MarkHillProtection();
    // [port-only] Tech buildings are placed BEFORE the hills stage, and the
    // vanilla hill code only keeps the foundation cells themselves fixed
    // (CanHostSlope's FirstObject clause). That leaves every neighbour free to
    // be raised or carved, so a hill can ring a tech building with ramp tiles -
    // visually the building sits in a slope crater. This step paints the hill
    // protection mark (work byte +69) on every tech-building foundation cell
    // AND on a flat apron around it, forcing the height field to stay at ground
    // level there and pushing the hill's slope band outside the apron.
    void MarkTechBuildingProtection();
    void PrepareOrganicBuildingFlats();
    void ReserveOrganicReliefDatum();
    void ShiftWaterLandformDatums(int shift);
    void GenerateOrganicHills(bool microOnly = false);
    // Step 2 sub_5A2F50: build the height field (work +8) and the amplitude
    // field (work +16); the stage's only RNG consumer.
    void BuildHillHeightField();
    // Step 3 sub_6B2A70: allocate and seed the scratch elevation grid over
    // MouseClass's MapCoordBounds.
    void BuildElevationGrid();
    // Step 4 (inline at 0x5A361A): walk the work array and drive
    // sub_6B4100 / sub_6B4240 / sub_6B3E60 to raise or lower each cell to the
    // height field's target.
    void ApplyElevationLevels();
    // Step 5 sub_6B3850: turn each cell's four grid corners into its Level, its
    // SlopeIndex and its tile (rampBaseIndex_ + slope - 1, or clearTileIndex_).
    void FinalizeElevationSlopes();
    // Step 6 (inline at 0x5A36CB): collapse the 2x2 blocks whose slopes are
    // 5/6/7/8 or 11/12/9/10 into the 0xFFFF multi-cell-tile mark.
    void MergeSlopeBlocks();
    // Port-only final sweep (runs after MergeSlopeBlocks): the micro-slopes
    // FinalizeElevationSlopes lays down did not exist when PlaceCliffs ran, so
    // a CliffSet piece can end up with a raised wall cell (L8) diagonally
    // beside an L4..L6 ramp cell, its facade riding across the ramp. Any such
    // piece is taken back to t0 (art only; Level / SlopeIndex untouched), so
    // the ramp stays open and the game loader fills the placeholder.
    void RemoveCliffsOverRamps();
    void RepairRampCliffCorners();

    // ---- Creating LATs, rocks etc (0x599215) - all still stubs, see MapGenLAT.cpp ----
    // Step 1 sub_5A38C0: the three per-cell density doubles (+0x18/+0x20/+0x28),
    // written from this[23] * 0.01 for shore cells only.
    void PrepareLATDensities();
    // Step 2 sub_5A3AE0: LAT blobs on the placeholder cells, a SetupLAT refresh,
    // the tree patches and the overlay-168..177 tail.
    void ScatterLATBlobs(const std::set<MapGenConnections::XY>& reserved = {},
                         const std::set<MapGenConnections::XY>& groundRoutes = {});
    bool CanDecorateCoastalFloor(int x,int y) const;
    bool CanUseGroundDecoration(int plain, int transition) const;
    int GroundDecorationTile(uint32_t choice, int* materialPercent = nullptr) const;
    void PaintConcreteDecoration(const std::set<MapGenConnections::XY>& reserved,
                                 const std::set<MapGenConnections::XY>& groundRoutes);
    void ScatterSurfaceOverlays(const std::set<MapGenConnections::XY>& reserved);
    std::array<std::array<int, 5>, 2> GroundRockOverlays() const;
    int SurfaceRockWeight(const MapCell* cell) const;
    void ScatterSurfaceRocks(const std::set<MapGenConnections::XY>& reserved);
    // Step 3 (inline at 0x59923E): write 0.001 into work +0x20 and 0.005 into
    // work +0x28 for every cell.
    void ResetLATDensityFields();
    // Step 4 sub_5A4280: rock blobs on the flat unprotected placeholder cells,
    // then the same tree-patch loop.
    void ScatterRocks(const std::set<MapGenConnections::XY>& reserved = {},
                     const std::set<MapGenConnections::XY>& groundRoutes = {});
    // sub_5A4B60: best-first growth of a LAT / rock blob of `count` cells,
    // stamping work dword +0x3C with the seed's slot index.
    void PlaceBlob(MapCell* cell, int tileIndex, int count, int slotIndex,
                   bool allowLatToLat, const std::set<MapGenConnections::XY>& reserved,
                   bool avoidStartClear = false,
                   const std::set<MapGenConnections::XY>& groundRoutes = {},
                   std::optional<uint32_t> patchSeed = std::nullopt);
    // sub_5A45E0: plant up to `count` TREE01..TREE25 objects around the cell,
    // returning how many were planted. Route B: records MapTerrainObject.
    int ScatterTrees(MapCell* cell, int count, double probability);
    // The green patch loop the vanilla inlines TWICE, once at the end of
    // sub_5A3AE0 (0x5a3f6c - 0x5a40bd) and once at the end of sub_5A4280
    // (0x5a4433 - 0x5a45cf), with identical code. Factored here so the two
    // cannot drift apart.
    void PlaceGreenPatches();
    int TreeShoreDistance(const MapCell* cell) const;
    double TreeDensityMultiplier(const MapCell* cell,uint32_t salt) const;
    const char* TreeTypeForCell(const MapCell* cell,uint32_t choice) const;
    void RebuildVegetation(const std::set<MapGenConnections::XY>& reserved = {});

    // [???] ? 4 ???????????,??????????????
    // (TREE01..25,?? TIBTRE ??):?????????(CliffSet /
    // WaterCliffs)??? 0xFFFF ?????????????;?(RampBase /
    // CliffRamps / RampSmooth)??????????????????
    void PruneTerrainTrees();

    // [???] ?????????????? 6x6 ?(??? 2x2 ?????
    // 2 ?)????? AddTiberium / CreateLATs ?????,???????
    // ????,?????????
    static constexpr int kStartClearOuter = 2;
    static constexpr int kStartClearSize = 2 + 2 * kStartClearOuter;
    static constexpr uint8_t kStartTerrainShoulder = MapGenControls::MaximumPlayers+1;
    bool IsStartBuildingApron(int x, int y, const StartingAreaPlan* starts = nullptr) const;
    bool IsStartClearArea(int x, int y, const StartingAreaPlan* starts = nullptr) const;
    bool IsStartExpansionArea(int x, int y) const;
    // [???] ??/???? 10x10(??? 2x2 ????? 4 ?)?
    bool IsStartTerrainReserved(int x, int y) const;
    int OreBudget() const;
    using PlayerResourceBudget = std::array<std::array<int,5>,2>;
    // Owned by a planning stage and read only while geometry, objects and
    // start coordinates still match the snapshot used to build these routes.
    struct StartingTravelRoutes {
        std::set<MapGenConnections::XY> occupied;
        MapGenConnections::WheelNetwork wheel;
        std::vector<MapGenConnections::WheelNetwork::RouteTree> fromStarts;
    };
    StartingTravelRoutes SurveyStartingTravelRoutes(const MapGenConnections::Snapshot& scene,
        const std::set<MapGenConnections::XY>& occupied) const;
    bool PreservesSharedResourceRoutes(const MapGenConnections::Snapshot& scene,
        const std::set<MapGenConnections::XY>& occupied, const StartingTravelRoutes* prepared = nullptr) const;
    bool RefitSharedResources(const MapGenConnections::Snapshot& scene, const StartingTravelRoutes* prepared = nullptr);
    void AuditResources(const MapGenConnections::Snapshot& scene,
        std::vector<MapGenConnections::Issue>& issues, std::optional<StartingTravelRoutes>* prepared = nullptr) const;

    // Rules INI tech candidates, with their scores and art foundations.
    void LoadNeutralTechBuildings();

    // The country list the multiplayer .yrm [Houses] ledger wants: the rules INI
    // [Countries] section in index order, plus each country's [<country>] Color.
    // Read once per map; an absent rules INI leaves the list empty, and the
    // writer then falls back to the neutral house alone (see MultiplayerHouse).
    void LoadMultiplayerHouses();

    // Step 2 of that stage - sub_5A1FB0 (0x5A1FB0). Paints each starting point's
    // surroundings (400-cell nearest-first flood from the waypoint).
    bool PaintStartingPointTerrain();

    // A river attempt uses the sub_59D510 trunk walk and its shore passes.
    // A nonzero startXY supplies a packed inlet with its heading in radians.
    // A zero start chooses a map edge and heading.
    struct RiverConfluence {
        const std::vector<MapGenConnections::XY>& trunk;
        size_t station;
        MapGenConnections::XY bridgeReach;
        int minimumChord, maximumSteps, waterBudget;
    };
    struct IslandRiverBoundary {
        const std::vector<int>& landOwner;
        const std::vector<uint8_t>& openSea;
        int island, minimumChord, maximumSteps;
        bool inlandSource = false;
    };
    // An optional confluence ends the ordinary river walk at a station on
    // its trunk. The combined bed is fitted by the same native shore pass.
    bool GenerateRiver(int* startXY, double initialAngle,
                       std::vector<MapGenConnections::XY>* course = nullptr,
                       std::vector<std::vector<MapGenConnections::XY>>* branches = nullptr,
                       RiverOutlet* outlet = nullptr, int plannedWidth = 0,
                       MapGenConnections::XY* bridgeReach = nullptr, const IslandRiverBoundary* islandBoundary = nullptr,
                       int branchBudget = 0,
                       int tributaryLimit = 2, const RiverConfluence* confluence = nullptr);
    void CarveRiverTributaries(const std::vector<MapGenConnections::XY>& trunk, int width, int budget, int limit,
                              MapGenConnections::XY protectedCrossing,
                              std::vector<std::vector<MapGenConnections::XY>>& branches);
    bool RiverTributariesIntact(const std::vector<std::vector<MapGenConnections::XY>>& branches) const;
    static double RiverProfileVariation(double station, int period, uint32_t seed);
    static double RiverPoolVariation(double station, double width, uint32_t seed);
    MapGenConnections::XY ReserveRiverBridgeReach(const std::vector<MapGenConnections::XY>& course);

    // One river-mouth delta fan (replicates sub_59E740) - IMPLEMENTED.
    // Called by the river main loop's delta trigger (0x59ddf5) after all
    // six gates pass; carves a fan of water downstream of the river end
    // and, on success, advances the river mouth center 12 cells along the
    // fan heading so the main channel continues past the fan.
    //   genCode     generation code stamped on the fan cells
    //   startXY     packed first cell of the terminal cross-section
    //   endXY       packed last cell of the terminal cross-section
    //   direction   fan heading: 0 = -y, 2 = +x, 4 = +y, 6 = -x
    //   success     receives the result (vanilla v74[0])
    //   centerX/Y   river mouth center (in/out, advanced on success)
    void GenerateDelta(int genCode, int startXY, int endXY, int direction,
                       bool* success, double* centerX, double* centerY);

    // A zero seed asks for a standalone lake and a positive core area.
    // A supplied seed grows a mouth or edge lobe and leaves shoreline
    // placement to the caller. A zero area selects the legacy mouth size.
    bool GenerateLake(int seed, int targetArea, std::vector<MapGenConnections::XY>* basin = nullptr,
        unsigned siteSalt = 0, InlandWaterLayout layout = InlandWaterLayout::RiverBudget);
    int SelectLegacyLakeSeed();
    bool GenerateSmallLake();

    // Four full-map smoothing passes over one water body (replicates
    // sub_57A0C0). Repairs the cells stamped with genCode; all call sites
    // pass flag = 0. Returns false to fail the caller.
    // Implemented: body (work-array reset + four iterator passes sharing one
    // success flag), pass 1 (FloodFill), pass 2 (CleanupTile) and passes 3/4
    // (SelectShoreTile - decision logic plus placement tail, including the
    // sub_57B440 stamp for the families whose geometry is tabulated).
    bool BuildWaterShore(int genCode, int flag, bool isolateShore = false);

    // [FIX] Staircase-bend fill. Before shore pieces are stamped, carve the
    // inner tip of every staircase river bend so a continuous piece (shore15
    // family) becomes selectable. Idempotent; no-op when no bend is present.
    void FillStaircaseBends(int genCode);

    // [FIX] Unsolvable shore-corner fill. ??"2x2 ????"???????
    // ?????????????????(???? 1 ?):
    //   A ? ??????????????/?????????;
    //   B ? ???????????(NE-SW / NW-SE)???????????
    // ????? 6 ???? 0 ???? FillStaircaseBends ????
    void FillUnsolvableShoreCorners(int genCode);

    // Ring expansion / absorption of one water body (replicates
    // sub_5A0160, full body recovered). Grows the body carrying `genCode`
    // outward one ring per mode step: mode 1 = lakeshore, 2 = riverside,
    // 6 = large-scale absorption; centerX/Y + rangeX/Y delimit the working
    // rect (full map = 0, 0, 512, 512); flag != 0 also accepts cells of the
    // previous generation (genCode - 1) and stamps `level` on placeholder
    // cells. Returns false when the ring meets another generation's water.
    bool ExpandWaterBody(int genCode, int mode, int centerX, int centerY,
                         int rangeX, int rangeY, int flag, int level);

    // sub_5A0700 - ring 0 of the body carrying `genCode`: its boundary cells
    // (every body cell that has an in-diamond neighbour outside the body),
    // appended once per outside neighbour exactly as vanilla does.
    std::vector<CellStruct> BuildWaterRing(int genCode) const;

    // sub_4865D0 - true when the cell's tile belongs to the water / shore
    // families: [shorePieces_, +42), [waterTileIndex_, +14) and four 4-wide
    // families (the game globals nIdx_0 @0xAA073C, nIdx_1 @0xABB110,
    // nIdx_2 @0xAA1050, nIdx_3 @0xAA10A0 - all INI-filled locally).
    bool IsWaterFamilyTile(const MapCell* cell) const;

    // sub_4865B0 (0x4865B0) - the shore family test alone: the cell's
    // IsoTileTypeIndex is in [shorePieces_, shorePieces_ + 42). The narrower
    // sibling of IsWaterFamilyTile; its consumer is the hill stage's protection
    // pre-mark (sub_5A33F0).
    bool IsShoreTile(const MapCell* cell) const;

    // sub_4867B0 - "green ground" family test, the second seeding gate of the
    // Init-regions stage (used by sub_58CF90, sub_58C800 and sub_58E740). True
    // when the cell's IsoTileTypeIndex is
    //   dword_AA0E18                     the base of the GreenTile ground set
    //   or in [dword_AA0748, +16)        the ClearToGreenLat transition set
    // Both globals come from the theater INI's [General] keys of the same
    // names (see LoadTheaterTiles). NOTE: dword_AA0E18 is NOT the CliffSet
    // global - the CliffSet base lives at dword_AA1020 (= shoreTileIndex_).
    bool IsGreenGroundTile(const MapCell* cell) const;

    // sub_486790 - the ClearToSandLat family test the LAT stage's overlay tail
    // uses: the cell's IsoTileTypeIndex is in [clearToSandLatIndex_, +16).
    bool IsClearToSandLatTile(const MapCell* cell) const;

    // The four pave-family tile tests of sub_58F2C0 and its rectangle
    // predicates. Each base comes from the theater INI [General] key of the
    // same name (LoadTheaterTiles):
    //   sub_4866D0  IsPavedRoadTile     [pavedRoadsIndex_,    +15) "PavedRoads"
    //                                       game global dword_ABBEC8
    //   sub_4866F0  IsPavedRoadEndTile  [pavedRoadEndsIndex_, + 4) "PavedRoadEnds"
    //                                       game global dword_ABBEC4
    //   sub_486650  IsMiscPaveTile      [miscPaveTileIndex_,  +14) "MiscPaveTile"
    //                                       game global dword_AA10A4
    //   sub_486670  IsPaveTile          [paveTileIndex_,      +16) "PaveTile"
    //                                       game global dword_ABC2B0
    bool IsPavedRoadTile(const MapCell* cell) const;

    // The vanilla's "is this tile morphable" clause, read on an UNSIGNED index:
    //     tile < Array.Count || tile == 0xFFFF || Items[tile]->Morphable
    // so an unset index (0xFFFFFFFF) and anything out of range take the "OK"
    // branch and only a valid tile whose TileSet lacks Morphable fails.
    bool IsMorphableTile(int tile) const;

    // sub_6B2520 - can this cell host a slope? In the diamond, no overlay, no
    // object, work byte +69 clear and a morphable tile.
    bool CanHostSlope(int16_t x, int16_t y);

    // ---- the hills stage's level-apply helpers (sub_6B4100 / 6B4240 / 6B3E60
    //      / 6B3A80), all driven by ApplyElevationLevels ----
    // sub_6B4100: the cell's level according to the elevation grid.
    int  ElevationCurrentLevel(const MapCell* cell);
    // sub_6B4240: the four-corner raise/lower mask for one step.
    int  ElevationStepMask(const MapCell* cell, int step);
    // sub_6B3E60: apply one step to the 2x2 grid block at (x, y), journalling
    // every write so a rejected step can be undone.
    bool ApplyElevationStep(int delta, int16_t x, int16_t y, unsigned int mask);
    // sub_6B3A80: validate a step, propagating the correction to the 8
    // neighbouring grid points (recursive).
    bool ValidateElevationStep(int delta, int16_t x, int16_t y);
    int  ElevationCornerAt(int index) const;
    bool ElevationIndexInRange(int index) const;
    void RollbackElevationJournal();

    // One journal entry: the grid point and the corner value it held. The
    // vanilla's dword_B0B654 buffer, 12 bytes per entry (x, y, old value).
    struct ElevationWrite
    {
        int index;
        int oldCorner;
    };
    std::vector<ElevationWrite> elevJournal_;

    bool IsPavedRoadEndTile(const MapCell* cell) const;
    bool IsMiscPaveTile(const MapCell* cell) const;
    bool IsPaveTile(const MapCell* cell) const;

    // Candidate-center search (sub_5A08D0). Picks a candidate center by
    // probability density; returns false when none qualifies.
    //   canyon lift (0x59e3a6): density 0.01, flag 1, rect {0,0,512,512},
    //                           anchor = the river's start cell - outputs
    //                           discarded
    //   delta fan   (0x59ec6a): density 0.003, flag 0 - outputs are the fan
    //                           center (doc §7 X_11 / v123)
    // The routine also mutates the work array: it stamps the generation code
    // on every absorbed cell (data[14]), sets the ring marker (byte 75) and
    // the visited marker (byte 15), and - when flag != 0 - walks the leftover
    // heap setting byte 56.
    bool FindCandidateCenter(int genCode, double density, const int* rect,
                             const CellStruct& anchor, int flag);

    // River rollback (sub_59D510 LABEL_151, 0x59e538 - 0x59e629): restore the
    // cells carrying `genCode` - and, when the river had placed a delta, those
    // carrying `genCode - 1` - to plain land at baseLevel_. Always returns
    // false so call sites read `return RollbackRiver(...)`.
    bool RollbackRiver(int genCode, int deltaCount);

    const MapSizeResult& GetSize() const { return size_; }

    // The radar base image the last ComputeRadarImage() produced, for the UI's
    // preview panel. Empty until a generation has run.
    const RadarImage& GetRadarImage() const { return radarImage_; }

    // ---- the progress ladder (sub_598960's sub_643C50 ticks) --------------
    // The vanilla advances its progress-bar object (dword_AC4F58) at fixed
    // points of the main flow: 55, 60, 65, 70, 75, 80, 85, 90, 95 percent and,
    // as the opening action of Done, 100 percent. On the single-player path
    // that is `sub_643C50(&progress, 0, percent, NaN)` - the network path pumps
    // the session instead (sub_69AE90 with the doubled argument 154..199). The
    // port takes the single-player semantics: ReportProgress forwards the
    // percentage to an optional sink, which the UI uses to draw the number.
    //
    // The values come from the main flow (today WinMain), because that is where
    // the vanilla emits them; see the ladder table in 5994B0_Done.c.
    typedef void (*ProgressSink)(void* context, int percent);

    // Installs / clears the sink. Done() clears it again, which is the port's
    // stand-in for sub_643E70 (that routine zeroes the progress object's hWnd).
    void SetProgressSink(ProgressSink sink, void* context);

    // One tick: clamps to 0..100, remembers the value and calls the sink.
    void ReportProgress(int percent);

    // The last value reported (0 before the first tick).
    int GetProgressPercent() const { return progressPercent_; }

    const RMGSettings& GetSettings() const { return settings_; }
    double VegetationPercent() const { return config_.effectiveVegetation>=0?config_.effectiveVegetation:globalOptions_.vegetation; }
    bool GetIniLoaded() const { return iniLoaded_; }

    // Cell slot array (512-stride). Diamond cells point into the pool,
    // everything else is nullptr (InvalidCell sentinel).
    MapCell* const* GetCellSlots() const { return cellSlots_; }
    int GetSlotRows() const { return slotRows_; }
    int GetCellCount() const { return cellCount_; }

    // [FA2sp] One cell by diamond coordinate, nullptr when outside the map.
    // cellSlots_ is a [y * slotStride_ + x] array; the retail engine pins the
    // stride at 512, this port sizes it from the map so w+h can exceed 512.
    MapCell* GetCellAt(int x, int y) const
    {
        if (cellSlots_ == nullptr)
            return nullptr;
        if (x < 0 || x >= slotStride_ || y < 0 || y >= slotRows_)
            return nullptr;
        return cellSlots_[static_cast<size_t>(y) * static_cast<size_t>(slotStride_)
                          + static_cast<size_t>(x)];
    }

    // [FA2sp] Ledgers the .map writer used to read; the editor integration
    // consumes them straight into CMapData instead.
    const std::vector<MapStructure>& GetStructures() const { return structures_; }
    const std::vector<MapTerrainObject>& GetTerrainObjects() const { return terrainObjects_; }

    const WorkCell* GetWorkCells() const { return workCells_; }
    int GetWorkCellCount() const { return size_.workSide * size_.workSide; }

    bool GetRandom25Flag() const { return random25Flag_; }

    int GetWaterAmount() const { return waterAmount_; }
    const MapGenConfig& GetEffectiveConfig() const { return config_; }
    const std::vector<StartingPointRecord>& GetStartingPoints() const { return startingPoints_; }
    const std::vector<std::vector<MapGenConnections::XY>>& GetStartingAreas() const { return startingAreas_; }
    const std::vector<RiverCourse>& GetRiverCourses() const { return riverCourses_; }
    const std::vector<std::vector<MapGenConnections::XY>>& GetTributaryCourses() const { return tributaryCourses_; }
    const std::vector<uint8_t>& GetStartingTeams() const { return startingTeams_; }
    std::vector<PlayerResourceBudget> MeasureResourceBudgets() const;
    const auto& GetResourceApproaches() const { return resourceApproaches_; }
    const std::array<int, 5>& GetStartingResourceBudget() const { return startingResourceBudgets_.front(); }
    const std::array<int, 5>& GetWildResourceBudget() const { return wildResourceBudget_; }

    // [FA2sp] Theater tile-family indices, exposed so the host can log them.
    // All -1 means LoadTheaterTiles found no INI, which makes every stage
    // stamp garbage tiles.
    int GetWaterTileIndexDebug() const { return waterTileIndex_; }
    int GetShorePiecesDebug() const { return shorePieces_; }
    int ShoreSlot(int tile) const
    {
        return shorePieces_ >= 0 && tile >= shorePieces_ && tile < shorePieces_ + 42
            ? tile - shorePieces_ + 1 : 0;
    }
    int GetGreenTileDebug() const { return greenTileIndex_; }

    // [????] ???? FinalTerrainAudit ???(Done ????)?
    const TerrainAuditStats& GetTerrainAuditStats() const { return terrainAudit_; }
    const PrimaryIslandFootprint& GetPrimaryIslandFootprint() const { return primaryIslandFootprint_; }

    R250Random& RNG() { return rng_; }

    // Diamond existence test (MapClass::CreateEmptyMap):
    //   W' < x+y <= W'+2H'  and  |x-y| < W'
    bool CellExists(int x, int y) const
    {
        int s = x + y;
        if (s <= size_.mapWidth || s > size_.mapWidth + 2 * size_.mapHeight)
            return false;
        int d = x - y;
        if (d < 0) d = -d;
        return d < size_.mapWidth;
    }

private:
    friend struct TerrainTests;
    MapSizeResult CalcMapSize(const MapGenConfig& cfg) const;
    void InitCells();
    void InitWorkArray();
    void FillWorkCoords();
    void PaintSurfacePatterns(const std::set<MapGenConnections::XY>& reserved = {},
                              const std::set<MapGenConnections::XY>& groundRoutes = {});
    void DressDecorativeTerrain(const std::set<MapGenConnections::XY>& reserved = {});

    // ---- BuildWaterShore (sub_57A0C0) support ----
    // Work array accessor by linear index (sub_58C2C0): base + 80 * index.
    WorkCell& WorkAtLinear(int index) { return workCells_[index]; }

    // Work array accessor by diamond coords (sub_58C2A0): base + 80*x + 80*W'*y.
    WorkCell& WorkAt(int x, int y) { return workCells_[x + size_.workSide * y]; }

    // ---- DecorateWaterTiles (sub_59C630) support ----
    // Detail-tile stamping (sub_5A6C10). Stamps the isotile type `tileIndex`
    // and its whole image footprint anchored at `packedCoords`: per footprint
    // cell with an image frame, Height = col + row * CellsInX,
    // IsoTileTypeIndex = the type's ArrayIndex, SlopeIndex = frame[+0x2A],
    // Level = level + frame[+0x28] - 4 (only when level != -1), and the work
    // generation mark (byte 56) = genCode. The geometry comes from the family
    // footprint tables (CliffSet and the other cliff-like sets) plus the eight
    // water detail tiles (waterTileIndex_ + 0..7), which measure as full 2x2
    // rectangles with Z = 0; SlopeIndex (frame[+0x2A]) is not tabulated and is
    // written as 0 - see the definition.
    void PlaceWaterDetailTile(int tileIndex, int packedCoords, int genCode,
                              int level);

    // ---- Init regions (0x598C24) support - the stage subordinates ----
    // Declared and called by InitRegions; all of them are implemented:
    // ReleaseRegionObject (sub_5AC290), SeedRegionsFromWaterCells (sub_58CF90),
    // BuildRegionFromCell (sub_58C800, the shared "cell -> region record"
    // builder both seeders call), GrowRegionBody (sub_58E740),
    // CollectRegionBoundary (sub_58D410, the input list the two body passes
    // share), SweepRegionBody (sub_58E9B0) and AssignRemainingCells (sub_58D010).
    void ReleaseRegionObject(MapRegion* region, bool freeObject);  // sub_5AC290
    void ClearRegions();
    // sub_58BF70 - the region record constructor: operator new(0x50) with
    // id = dword_ABED14 (then ++), level = the anchor cell's Level, waterFamily =
    // sub_4865D0 of the anchor cell, cellCount / byte +26 / byte +0x24 = 0, empty
    // cell list and zeroed bounding rect, appended to the global region array.
    // Shared by BuildRegionFromCell (which then overwrites level / waterFamily)
    // and by SplitOrDropRegion.
    MapRegion* CreateRegionRecord(int packedCoords);
    void SeedRegionsFromWaterCells();                              // sub_58CF90
    MapRegion* BuildRegionFromCell(MapCell* cell);                 // sub_58C800
    void GrowRegionBody(MapRegion* region, int passes);            // sub_58E740
    // sub_58D410 - the region's boundary cells (the seed list of pass 0 of
    // GrowRegionBody and of SweepRegionBody): every cell carrying the region id
    // that has at least one in-diamond neighbour with a different region mark.
    std::vector<CellStruct> CollectRegionBoundary(MapRegion* region) const;
    void SweepRegionBody(MapRegion* region);                       // sub_58E9B0
    void AssignRemainingCells(unsigned char flag);                 // sub_58D010

    // ---- Making regions (0x598D44) support - the stage subordinates ----
    // Declared and called by MakeRegions. Every one of them is implemented:
    // RebuildRegionBodies (sub_58EBC0), its callee SplitOrDropRegion
    // (sub_58D620), the latter's priority helper RegionNodePriority
    // (sub_58C6F0), ReseedRegions (sub_58EF10), CliffPass (sub_579010),
    // LinkRegionNeighbours (sub_58F0C0), CarveRegionRamps (sub_5905D0),
    // FixCliffLevels (sub_5A19E0), PlaceCliffs (sub_578E60), CorrectCliffTiles
    // (sub_5A17F0) and FillGreenPlaceholders (sub_59B740). The decompiles are in
    // the project's decompile folder - see 598D44_MakingRegions.c.
    void RebuildRegionBodies();        // sub_58EBC0  rebuild + settle/merge
    // sub_58D620 - the merge pass's per-region callback: split / drop one large
    // region; returns true when the region was consumed (the caller then removes
    // and deletes it) and false when it must be kept. Vanilla returns 0 right
    // away when byte +26 is already set.
    bool SplitOrDropRegion(MapRegion* region);
    // sub_58C6F0 - the priority key of one growth node:
    //   theta = (dx == 0) ? pi/2 : TableAtan(-dy/dx) (+ pi when dx < 0);
    //   diff  = |theta - angle| wrapped into [0, pi];
    //   key   = Random() * kUnitScale * 2.5 + diff * 1.5 + dist * 0.15;
    // (dx, dy) = cell - seed and dist = sqrt(dx^2 + dy^2). Consumes ONE RNG draw.
    double RegionNodePriority(CellStruct seed, CellStruct cell, double angle);
    bool ReseedRegions(bool prepareCliffHeights = false, RegionalContourPlan* contours = nullptr); // sub_58EF10
    // sub_579010 - one recursive step of the "fill the depressions" pass
    // ReseedRegions runs over the whole diamond (§12.6.1 of the project notes).
    // Its only `return 0` sits behind `mode != -1`, so with the -1 the caller
    // passes it always answers 1.
    bool CliffPass(MapCell* cell, int mode);
    // sub_579B70 - the 8-bit height-direction mask of one cell: bit d is set when
    // the neighbour in direction d (Neighbours order) is exactly one Level higher
    // and is not a cliff-family tile. Bit layout: N 0x80, NE 0x01, E 0x02,
    // SE 0x04, S 0x08, SW 0x10, W 0x20, NW 0x40. Cells outside the diamond and
    // cells whose work byte +74 is 0 answer 0. Non-const: like the vanilla it
    // touches the shared InvalidCell sentinel through CellAt.
    int CliffMask(const MapCell* cell, bool requireEnabled = true) const;
    int CliffSlotForHeightfield(const MapCell* cell, bool requireEnabled) const;
    void CaptureCliffGround();
    int CliffGroundLevel(const MapCell* cell) const;
    // sub_4863D0 - the cliff-family tile test CliffMask needs: true when the
    // cell's tile is inside one of the cliff-like families (CliffSet 40 wide, the
    // four 4-wide waterfall families - with a per-family SlopeIndex test on their
    // first and fourth tile -, CliffRamps 20, WaterCaves 4, BridgeSet 16,
    // WoodBridgeSet 16, DestroyableCliffs 2 and WaterCliffs 28).
    bool IsCliffFamilyTile(const MapCell* cell) const;
    // sub_58F0C0 - build one region's neighbour-id vector (region +4).
    void LinkRegionNeighbours(MapRegion* region);
    // sub_5905D0 - carve the ramps between one region and its neighbours.
    void CarveRegionRamps(MapRegion* region);
    // sub_590970 - try to carve one ramp at `coords` towards the region
    // `targetId`; `owner` is the region the ramp is carved for (the vanilla keeps
    // it in ecx, so the builders receive it as their hidden `this`), `ratio` is
    // the caller's attempt counter * 0.01. Returns non-zero when a ramp was
    // carved.
    int CarveRampAt(MapRegion* owner, CellStruct coords, int targetId, float ratio, int span = 8,
        const std::function<bool()>& fitsRoute = {});
    // sub_590FD0 - the ramp direction mask sub_590970 dispatches on, plus the
    // `ok` flag it starts at 1 and may clear. Called as
    // sub_590FD0(&coords, &flag, regionId, ratio).
    int RampMask(CellStruct coords, bool& ok, int regionId, double ratio);
    // sub_5A1E50 - true when the region `regionId` owns at least `threshold` cells
    // inside the w x h rectangle whose top-left cell is (x, y). The work marks are
    // counted row by row and the threshold is tested as the count grows, so the
    // scan stops early; cells outside the diamond are skipped.
    bool RectHasRegionCells(int x, int y, int w, int h, int regionId, int threshold);
    // sub_58D070 / sub_5A0090 - write the region-id mark (work[+56]) of one cell.
    void SetWorkMark(CellStruct coords, int value);
    // sub_594010 - the ramp builders' coverage precondition: all four corners of
    // the w x h rectangle at (x, y) must sit in the usable area, and every cell of
    // it must be marked with `owner->id` or `targetId` and carry a placeholder
    // tile (sub_486380). Any other cell answers false.
    bool RampRectClear(MapRegion* owner, int x, int y, int w, int h, int targetId);
    // F2I64(Random() * 2^-31) - the 0/1 draw sub_590970 jitters the ramp strips
    // with (each call is one RNG draw; the value is below 2 so the vanilla's
    // rejection loop never repeats).
    int DrawZeroOrOne();
    // The seven directed ramp builders sub_590970 picks between by mask pattern;
    // each takes the region the ramp is for (the vanilla's ecx), the two corner
    // coords of the strip it may carve and the region it ramps towards, and
    // answers non-zero when it placed the ramp. Named by their vanilla addresses
    // until their bodies are ported (the numbers are only ordinals):
    void StampCornerRampArt(const MapGenConnections::CornerRampParts& ramp, int targetId, int crest);
    int RampBuilder1(MapRegion* owner, CellStruct from, CellStruct to, int targetId);   // sub_593AF0
    int RampBuilder2(MapRegion* owner, CellStruct from, CellStruct to, int targetId);   // sub_593550
    int RampBuilder3(MapRegion* owner, CellStruct from, CellStruct to, int targetId);   // sub_593030
    int RampBuilder4(MapRegion* owner, CellStruct from, CellStruct to, int targetId);   // sub_592440
    int RampBuilder5(MapRegion* owner, CellStruct from, CellStruct to, int targetId);   // sub_591D80
    int RampBuilder6(MapRegion* owner, CellStruct from, CellStruct to, int targetId);   // sub_591740
    int RampBuilder7(MapRegion* owner, CellStruct from, CellStruct to, int targetId);   // sub_5910F0
    // sub_5A7250 / sub_5A7440 / sub_5902C0 - the three rectangle predicates the
    // lateral-corridor builder (sub_58F2C0) gates its blocks with. All three
    // first run the diamond test on the four corners of {x, y, w, h} (the same
    // window CellExists tests: dword_ABED04 / dword_ABED08) and then walk the
    // rectangle row by row, rejecting the whole block on the first bad cell:
    //   TileRectClear       sub_5A7250 - a PavedRoads cell fails unless
    //                                     allowPavedRoads, a PavedRoadEnds cell
    //                                     unless allowPavedRoadEnds; otherwise
    //                                     the cell must be a placeholder (0 /
    //                                     0xFFFF) or a MiscPaveTile / PaveTile.
    //   TileRectLevelClear  sub_5A7440 - the same, plus every cell must carry
    //                                     the Level of the rectangle's first
    //                                     cell; both road families share the one
    //                                     flag.
    //   OverlayRectClear    sub_5902C0 - walks (w + 1) x (h + 1) cells and
    //                                     requires OverlayTypeIndex == -1, the
    //                                     first cell's Level, and a placeholder
    //                                     or water-family (sub_4865D0) tile.
    bool TileRectClear(int x, int y, int w, int h, bool allowPavedRoads,
                       bool allowPavedRoadEnds);
    bool TileRectLevelClear(int x, int y, int w, int h, bool allowRoads);
    bool OverlayRectClear(int x, int y, int w, int h);

    // sub_5904B0 - the bridge repair hut placer of sub_58F2C0. Scans the
    // (w + 1) x (h + 1) rectangle for a cell with OverlayTypeIndex == -1, a
    // placeholder tile and no object, and answers whether it found one. The
    // vanilla then puts a Neutral-owned "CABHUT" building there, so a found cell
    // also stops the caller's wider fallback rectangle from being searched.
    int PlaceBridgeRepairHuts(const std::array<MapGenConnections::BridgeRepairEnd, 2>& ends,
        const std::set<MapGenConnections::XY>& reserved = {});
    std::vector<std::vector<MapGenConnections::XY>> BridgeRepairHutRoutes(const MapGenConnections::Snapshot& scene,
        const MapGenConnections::BridgeRepairEnd& end, const std::set<MapGenConnections::XY>& occupied,
        const std::set<MapGenConnections::XY>& reserved = {});
    void CommitBridgeRepairHut(const MapGenConnections::BridgeRepairEnd& end,
        const std::vector<MapGenConnections::XY>& route);
    void PlanBridgeRepairHuts();
    void PlaceBridgeDamage(const MapGenConnections::Snapshot& scene);

    // The hut sub_5904B0 drops on the cell found above: the bridge repair hut.
    // The vanilla path (0x59054x - 0x5905b2):
    //   owner = HouseClass::FindByCountryIndex(
    //               HouseTypeClass::FindIndexOfName("Neutral"));
    //   index = sub_45E7B0("CABHUT");      // BuildingTypeClass::Array ID scan
    //   building = new BuildingClass(0x720 bytes);
    //   BuildingClass::CTOR(building, BuildingTypeClass::Array.Items[index],
    //                       owner);
    //   building->Unlimbo({ coords.X * 256 + 128,
    //                       coords.Y * 256 + 128, 0 }, DirType_North);
    // The port has no game object system, so route B is used instead: the hut is
    // appended to structures_ (see MapStructure) and the cell's AltFlags is
    // marked as occupied, which is the part of Unlimbo that the placer above
    // depends on.
    void CreateNeutralBridgeRepairHut(CellStruct coords);

    // The cross-section gate of sub_58F2C0's four probe walks: the two cells
    // (x, y) and (x + 2, y) (horizontal band) or (x, y) and (x, y + 2) (vertical
    // band) must both lie in the usable area (checkLevel 1) and neither may be a
    // cliff-family tile. A failing pair ends the walk.
    bool CorridorBandClear(int x, int y, bool horizontal);

    // sub_58F2C0 - the lateral-corridor (paved strip) builder the water-family
    // branch of CarveRegionRamps runs for every pair of same-Level regions that
    // touch the water region `water`: it picks a random cell of `water`, grows
    // a 3-wide corridor out of it until the two ends sit on regionA / regionB,
    // and stamps the corridor with overlays and paved-road tiles. The result is
    // discarded by the caller (vanilla's char return).
    void LinkSameLevelRegions(MapRegion* water, MapRegion* regionA, MapRegion* regionB);
    // The id -> record lookup the Making-regions helpers repeat inline: a linear
    // scan of regions_ comparing +8. Returns nullptr when no record carries the id
    // (vanilla reads one record past the array in that case).
    MapRegion* FindRegionById(int id) const;
    // MapClass::IsWithinUsableArea(cell, checkLevel) - the "playable diamond" test
    // that several ramp helpers gate on. It differs from CellExists in three ways:
    // the band is shifted by the cell's Level (+1 more when the cell carries a
    // SlopeIndex), it is bounded by VisibleRect instead of the whole map rect, and
    // it allows two extra cells at the far end. VisibleRect is the scenario's
    // [Map] LocalSize = {2, 5, W, H} (DisplayClass::LoadFromINI reads "LocalSize"
    // at 0x4ad760 and hands it to sub_654490 = MapClass::SetVisibleRect), so the
    // usable band is |x - y| < W and x + y within (level + W' + 10,
    // level + W' + 2H + 12].
    bool IsWithinUsableArea(CellStruct coords, bool checkLevel);
    // sub_578640 itself: the same band, but computed from an explicit rectangle
    // instead of the canonical LocalSize. sub_594870 calls it with the rect
    // inflated by (4, 4, -8, -8), which is a tighter band than the canonical
    // one. IsWithinUsableArea delegates here.
    bool IsWithinUsableRect(CellStruct coords, bool checkLevel,
                            int visX, int visY, int visW, int visH);
    void FixCliffLevels();             // sub_5A19E0  cliff edge/corner +-4 fix-up
    void PlaceCliffs(const std::vector<MapCell*>* window = nullptr, bool mergeGaps = true,
                     const RegionalContourPlan* contours = nullptr);
    // sub_579620 - one cliff piece: resolves which CliffSet slot (the vanilla's
    // n34, 1..40) the cell's neighbourhood calls for and stamps it through
    // PlaceIsoTile. Answers false to stop the driver's walk.
    bool PlaceCliffPiece(MapCell* cell, int genCode);
    void StampHighwayCliffMates(const RegionalContourPlan* contours, int datum);
    bool JoinFixedHighwayCliffPort(const MapGenConnections::Snapshot& catalogue,
        const MapGenConnections::Placement& anchor, const MapGenConnections::Port& port, bool assembleReturn = false,
        const MapGenConnections::CliffRimAttachment* attachment = nullptr,
        MapGenConnections::TerrainCells::Entries* plannedReturn = nullptr);
    // Port-only pre-stamp guard: true when the CliffSet piece `slot` (1..40)
    // has a raised wall cell (z >= 4) riding a ramp BODY - 8-neighbour ramp
    // cells all >= 2 levels below with no same-level ramp-top seam.
    bool CliffPieceHitsRamp(const MapCell* anchor, int slot);
    // True when a proposed L8 cliff wall cell at (wx,wy) rides down a ramp
    // face (a low ramp neighbour exists but no ramp meets it at L7+).
    bool IsCliffWallRiding(int wx, int wy, int wallLevel);
    bool HasRampTopSeam(int wx, int wy, int wallLevel, int faceDX, int faceDY) const;
    bool IsRampArtCell(const MapCell* n) const;
    // True only for the multi-cell SlopeSetPieces family (3x4/4x3 ramp faces)
    // whose art can reach a diagonally adjacent wall's screen space.
    bool IsBigRampPiece(const MapCell* n) const;
    // Re-stamp the surviving footprint cells of a ramp-rejected CliffSet
    // piece as smaller art (C8 vertical strip, C34 corner, C12-14 feet)
    // instead of leaving t0 flat ground. Returns the number of cells written;
    // 0 means every wall cell was rejected (no survivor) and the caller should
    // fall back to stamping the full piece, because a bare L4/L8 height gap
    // with no facade is worse than a minor ramp/wall z-fight.
    int TrimCliffPieceForRamp(const MapCell* anchor, int slot);
    void CorrectCliffTiles();          // sub_5A17F0  cliff correction pass
    // Port-only post pass (a Westwood-unfixed corner): replace CliffSet pieces
    // whose footprint cells were swallowed by CliffRamps / other CliffSet
    // pieces, and fill asymmetric foot rows of one-row wall pieces.
    void RepairCliffPieces();
    // sub_5A1350 - the corrected CliffSet tile for one cliff tile: maps the
    // family slot (tile - shoreTileIndex_) to the mate its neighbourhood calls
    // for, consuming one RNG draw on most slots.
    int ResolveCliffVariant(int tile);
    // Array.Items[tile]->CellsInX for a CliffSet tile - the family's column
    // count, tabulated as kCliffFootprints[slot].w (Height is encoded as
    // col + row * CellsInX, so this inverts it). Lives in MapGenRiver.cpp next
    // to that table.
    int CliffCellsInX(int tile) const;
    void FillGreenPlaceholders();      // sub_59B740  fill leftovers near green

    // ---- Recalculating cell attributes (0x598E1F) support ----
    // The stage walks the diamond and calls CellClass::RecalcAttributes
    // (sub_47D2B0) once per cell with cellLevel = -1, i.e. "recompute everything
    // except the level". RecalcAttributes looks the cell's overlay up in
    // OverlayTypeClass::Array, so the port loads its stand-in first - the same
    // thing OverlayTypeClass::LoadFromINI (0x5FE770) does for the engine - from
    // the rules INI ([OverlayTypes] plus the per-overlay Land / Tiberium /
    // NoUseTileLandType keys). See MapGenRecalc.cpp.
    void LoadOverlayTypes();
    bool IsRockOverlay(int index) const;

    // sub_56D3F0 - the shared index of the two parallel cell-attribute arrays
    // (LevelAndPassability and LevelAndPassabilityStruct2): x + y * (W' + H' + 1)
    // clamped into [0, count). That is exactly the index our work array uses
    // (workCells_ / WorkAt), so the tables line up with it one for one.
    int PassabilityIndex(int x, int y) const;

    // Loads every isotile's TMP image (the tiles under the project's tile-art
    // folder: <name><nn>.tem for theater 0, .sno for theater 1) and tabulates,
    // per tile, each cell's frame / terrain type / ramp type. Called once per
    // map, before the Recalculating-cell-attributes stage runs.
    void LoadTileCellAttrs(int theater);

    // The four helpers RecalcAttributes (sub_47D2B0) reaches. `cell` is the
    // cell's Height, i.e. its offset inside the tile - see TileCellAttr.
    //   sub_544C20 - the tile's `cell` carries an image frame
    //   sub_544BE0 - its LandType (TMP terrain type through dword_8288E4)
    //   sub_5471B0 - its ramp type
    //   sub_547150 - writes CellsInX and the Y adjustment the caller reads
    bool TileCellHasFrame(int tile, int cell) const;
    int  TileCellLandType(int tile, int cell) const;
    int  TileCellRampType(int tile, int cell) const;
    bool TileCellImageInfo(int tile, int cell, int* cellsInX, int* yAdjust) const;

    const TileCellAttr* TileCellAttrAt(int tile, int cell) const;

    // dword_8288E4 @ 0x8288E4 - the 16-entry TMP terrain type -> LandType table
    // sub_544BE0 reads. Values outside 0..15 answer LandType_Clear.

    // Fills GroundType::Array from the rules INI's twelve floor sections.
    void LoadGroundTypes();
    const GroundTypeInfo& GroundTypeFor(int landType) const;

    // Fills TiberiumClass::Array from the rules INI's [Tiberiums] list.
    void LoadTiberiums();

    // ToTiberiumIdx (0x5FDD20) - which ore type the overlay belongs to, or -1
    // when it is not an ore at all. Note the vanilla answers 0 (not -1) for an
    // ore overlay that matches no table entry, and its caller only tests "-1",
    // so both outcomes mean "yes, this is ore" here too.
    int ToTiberiumIdx(int overlayIndex) const;

    // sub_483C80 - the cell's Passability, decided in this order:
    //   outside the usable area       -> OutsideMap
    //   overlay Crushable             -> Crushable
    //   overlay Wall                  -> Destroyable
    //   overlay floor Cost[2] == 0    -> Impassable
    //   overlay IsARock               -> Impassable
    //   overlay IsRubble              -> Passable
    //   LandType Water / Beach        -> Water / Beach
    //   floor Cost[2] <= 0.01         -> Impassable
    //   nothing on the cell           -> Passable
    // The vanilla then walks the cell's object list; the generator never puts an
    // object on a cell, so that walk always ends at Passable and is not modelled.
    void RecalcCellPassability(MapCell* cell);

    // CellClass::SetupLAT (0x47CA80). Rewrites cell->IsoTileTypeIndex when the
    // tile belongs to one of the LAT families, picking the family piece whose
    // four-neighbour pattern matches; see MapGenRecalc.cpp for the block list.
    void SetupLAT(MapCell* cell);

    // CellClass::RecalcAttributes (sub_47D2B0 @ 0x47D2B0, size 0xab4) - the one
    // call the "Recalculating cell attributes" stage makes per cell. `cellLevel`
    // is -1 at every call site in the generated map flow, meaning "do not change
    // the level".
    void RecalcAttributes(MapCell* cell, int cellLevel);

    // ---- FloodFill (sub_57A430) support ----
    // Tile predicates: sub_485060 (water tile, IsoTileTypeIndex in
    // [nIdx, nIdx+14)) and sub_486380 (placeholder tile, 0 or 0xFFFF).
    int WaterFillTile() const { return waterTileIndex_ + 8; } // WaterSet 09, one cell.
    bool IsWaterTile(const MapCell* cell) const;
    bool IsPlaceholderTile(const MapCell* cell) const;

    // Cell accessor mirroring MapClass::GetCellAt_MapCrd: the cell at (x, y),
    // or invalidCell_ (MapCoords stamped, tile 0) when the slot is null or out
    // of range.
    MapCell* CellAt(int x, int y);

    // Raw slot accessor (Cells.Items[index]) - no InvalidCell fallback;
    // nullptr when the index is out of range or the slot is null.
    MapCell* RawSlot(int index);

    // Same lookup, but never null: an out-of-range index or an empty slot
    // answers invalidCell_. The delta stage probes cells at fixed band offsets
    // that can land outside the diamond near the map edge, and the vanilla code
    // simply dereferences them because its slot array spans the whole 512x512
    // coordinate space.
    MapCell* SlotOrInvalid(int index);

    // 8-neighbour lookup (CellClass::GetNeighbourCell over the Neighbours
    // table): the cell one step from `cell` in direction `facing` (0 = N,
    // 1 = NE, ... 7 = NW), with the InvalidCell fallback.
    MapCell* GetNeighbourCell(const MapCell* cell, int facing);

    // TileNeighbourMask (sub_57B210): 8-direction connectivity mask of the
    // cell's water neighbours. mode 0 = require placeholder tile, mode 1 =
    // reject water tile, mode 2 = no tile gate. All modes return the same mask
    // when they do not early-return; a mask already cached in the work cell's
    // data[16] is returned as-is.
    int TileNeighbourMask(MapCell* cell, int mode);

    // Foundation-preview reset (sub_4A8BF0). Runs as the first statement of
    // BuildWaterShore; clears the DisplayClass foundation state carried in
    // foundationPreview_ (see FoundationPreviewState).
    void ResetPreviewState();

    // Foundation cell stamping (sub_4A95A0, YRpp DisplayClass::MarkFoundation):
    // sets or clears AltCellFlags_ContainsBuilding on every cell of the
    // foundation list foundationPreview_.Data, each taken relative to baseCell.
    void MarkFoundation(CellStruct baseCell, bool mark);

    // The three smoothing passes driven by BuildWaterShore:
    //   pass 1  FloodFill       (sub_57A430) - IMPLEMENTED; recursive flood
    //                                        fill, returns false on foreign-
    //                                        water pollution
    //   pass 2  CleanupTile     (sub_57A320) - IMPLEMENTED; placeholder tile
    //                                        reclaim (return ignored by caller)
    //   pass 3/4 SelectShoreTile(sub_57ACF0) - IMPLEMENTED (RNG draw, mask
    //                                        gate, n12 branch selection,
    //                                        mode-1 edge scans, plus the
    //                                        placement tail incl. the
    //                                        PlaceIsoTile stamp); consumes
    //                                        one RNG draw per cell.
    bool FloodFill(MapCell* cell, int genCode, int flag);
    int  CleanupTile(MapCell* cell, int genCode);
    bool SelectShoreTile(MapCell* cell, int mode, int genCode, int flag, bool isolateBody = false);

    // Foundation-preview center move (sub_4A91B0). Sets
    // foundationPreview_.CenterCell to `target` and returns the previous
    // center - the tail of SelectShoreTile uses it to point the isotile
    // foundation at the shore anchor cell. Vanilla has two branches; only
    // the CurrentFoundation_Data == null one is reachable here
    // (ResetPreviewState clears Data and nothing in the generation path ever
    // sets it again), which is exactly the swap below. The Data != null
    // branch (unmark the old footprint, mark the new one, recompute
    // InAdjacent / NoShrouded) and the "target == (0,0) -> read the mouse"
    // special case both need the live DisplayClass and never run.
    CellStruct SetFoundationCenter(CellStruct target);

    // Isotile foundation stamping (sub_57B440) - IMPLEMENTED, shared with the
    // cliff placement chain. Stamps the isotile currently selected in
    // currentBuildingType_ onto every cell of its foundation footprint,
    // anchored at foundationPreview_.CenterCell, subject to the vanilla
    // acceptance / occupancy rules.
    //   lo, hi    accepted existing-tile range (mode 1: 0..0, mode 2:
    //             shorePieces_..shorePieces_+41)
    //   level     the source cell's Level (vanilla reads a signed byte)
    //   genCode   generation code (forced to 0 when flag != 0)
    //   placed    out flag: cleared when the stamp is rejected
    //   flag      nonzero selects the "no generation code" variant
    // The caller (SelectShoreTile) ignores the return value and only reads
    // *placed, exactly as vanilla does.
    // Geometry source: the footprint is resolution-time data (the isotile type
    // object's ArrayIndex +0x294, foundation width +0x2E4 / height +0x2E8 and
    // the per-cell pointer array inside its SHP image at GetImage() + 0x10 -
    // all built by IsometricTileTypeClass::ReadINI from the theater's tile INI
    // and ART). The 42 shore footprints are therefore measured once from the
    // shipped tile art and tabulated in MapGen.cpp (see kShoreFootprints).
    bool PlaceIsoTile(int lo, int hi, int level, int genCode,
                      bool* placed, int flag);

    MapGenConfig config_;
    MapSizeResult size_;
    RMGSettings  settings_;
    bool         iniLoaded_;
    R250Random   rng_;

    // The engine's global Randomizer stand-in and the options it rolled. See
    // GlobalMapOptions; filled by RollGlobalOptions.
    R250Random      globalRng_;
    GlobalMapOptions globalOptions_;

    MapCell*  cellPool_;    // allocated CellClass objects (diamond cells)
    MapCell** cellSlots_;   // row-major pointer array with nullptr sentinel
    int       slotRows_;    // slot array height (W' + H' + 1)
    int       slotStride_;  // row pitch, == slotRows_ (retail hard-codes 512)
    int       cellCount_;   // number of diamond cells
    // Both the draft and the output use the same coordinate layout.
    // Indices keep a capture valid when selecting either cell pool.
    mutable std::vector<int> terrainCaptureOrder_;
    mutable MapGenConnections::TerrainCells::CoordinateLayout terrainCaptureLayout_;

    WorkCell* workCells_;

    // ---- the hill stage's scratch elevation grid (sub_6B2A70 - sub_6B3850) ----
    // Built over the map's MapCoordBounds with Left / Top as the origin and
    // (Right + 1) as the row stride - the vanilla's dword_B0B6EC / Left / Top /
    // dword_8759A4. Freed by FinalizeElevationSlopes (= sub_6B3850's tail).
    std::vector<ElevationEntry> elevGrid_;
    std::vector<int8_t> hillFlatLevels_;
    std::vector<uint8_t> startHillFlats_;
    // Values 1-8 identify playable area cells. The surrounding shoulder
    // holds its grade so native cliff feet can fit outside the area.
    std::vector<uint8_t> startAreaMask_;
    std::vector<std::vector<MapGenConnections::XY>> startingAreas_;
    MapGenControls::StartDistribution startingDistribution_ = MapGenControls::StartDistribution::Random;
    std::vector<MapGenConnections::XY> startingLayoutTargets_;
    // One-based team IDs in waypoint order, or an empty vector for solo layouts.
    std::vector<uint8_t> startingTeams_;
    // Ore cells, ore overlay amount, gem cells, gem overlay amount, pillars.
    // Owner bits credit contested deposits to every player who shares them.
    // Each budget stores ore cells/data, gem cells/data and pillar count.
    std::vector<uint8_t> resourceOwners_;
    std::vector<std::pair<MapGenConnections::XY,uint8_t>> resourceApproaches_;
    std::array<std::array<int, 5>, MapGenControls::MaximumPlayers> startingResourceBudgets_{};
    std::array<int, 5> wildResourceBudget_{};
    std::vector<uint8_t> waterfallApron_;
    const MapGenConnections::Snapshot* activeTerrainCatalogue_ = nullptr;
    mutable std::shared_ptr<const MapGenConnections::SurfaceRamps> hillSurfaceMetadata_;
    mutable std::shared_ptr<const MapGenConnections::SurfaceTerrains> surfaceTerrainMetadata_;
    mutable uint64_t hillSurfaceMetadataHash_=0;
    int elevLeft_;
    int elevTop_;
    int elevStride_;

    // Per-tile "Morphable" flag from the theater INI. The INI's own wording is
    // "Can this tile set be modified using the raise/lower ground function?" -
    // exactly what the hill stage does, so it levels only morphable tiles.
    // Indexed by the absolute tile index; filled by LoadTheaterTiles.
    std::vector<uint8_t> tileMorphable_;

    // The "Compute Radar Image" stage's product; see RadarImage. Filled by
    // ComputeRadarImage and read by the UI to draw the preview panel.
    RadarImage radarImage_;

    // ---- progress ladder state (see the public block) ----
    ProgressSink progressSink_;      // the port's stand-in for dword_AC4F58's
    void*        progressContext_;   // callback slot (+4) / hWnd (+100)
    int          progressPercent_;   // the slot-0 percentage (0 = reset)

    // ---- region system (Init regions / Making regions) ----
    std::vector<MapRegion*> regions_;   // vanilla dword_ABDF94 + count dword_ABDFA0
    int regionIdCounter_;               // vanilla dword_ABED14: the next region id

    // ---- [????] ????????(? TerrainAuditStats)----
    TerrainAuditStats terrainAudit_;
    uint64_t connectionRefineHash_[2] = {};
    bool connectionRefineValid_[2] = {};
    struct CliffDraftMemo;
    std::shared_ptr<CliffDraftMemo> cliffDraftMemo_;
    std::shared_ptr<MapGenConnections::RegionRepairMemo> regionRepairMemo_;
    int generatedBasins_ = 0;
    int generatedNetworks_ = 0;
    std::vector<CellStruct> plannedCliffExits_;
    static constexpr int kRampTrialRadius = 20;
    struct PlacedRamp { int x,y,region,level; };
    std::vector<PlacedRamp> placedRamps_;
    // The pre-ramp height field supplies the provisional cliff rim used
    // to distribute optional openings before its native tiles exist.
    std::vector<uint8_t> rampBoundaryLevels_;
    std::shared_ptr<const MapGenContours::ContourPlan> rampBoundaryContours_;
    void CaptureRampBoundaryContours();
    struct RampCellBackup {MapCell cell;WorkCell work;};
    struct RampTransaction {
        int x,y,level;
        std::vector<RampCellBackup> before;
        std::vector<PlacedRamp> linked;
        std::vector<MapGenConnections::XY> landings;
        // Ground that meets the shared edges of the native grade.
        std::vector<MapGenConnections::XY> bankCells;
        // Native dry cliff images already checked against the accepted grade.
        std::vector<MapGenConnections::Placement> wallApproaches;
        DryRampRimPlan rim;
    };
    void RegisterFixedRamp(const RampTransaction& ramp);
    void ReserveRampApproach(MapGenConnections::TerrainReservations& reservations,
        const MapGenConnections::Snapshot& catalogue, const MapGenConnections::Placement& ramp) const;
    void RefreshRampApproachReservations(const MapGenConnections::Snapshot& catalogue);
    std::vector<RampTransaction> rampTransactions_;
    // Actual native wings rejected by the previous region draft, scoped to
    // the retry of that height layout and its existing water contacts.
    std::set<std::array<int,4>> rejectedRampWings_;
    std::vector<RampCellBackup> beforeCliffs_;
    std::vector<uint8_t> beforeCliffDecor_;
    std::vector<CellStruct> placedBridges_;
    std::set<MapGenConnections::XY> scenicHighwayDecks_;
    bool dirtRoadsCreated_ = false;
    std::vector<int> naturalShoreCodes_;
    std::vector<uint8_t> shoreContourBand_;
    std::vector<uint8_t> shoreStyleCells_;
    std::vector<MapGenConnections::ContourPatch> earlyContourPatches_;
    enum class RiverShoreCell : uint8_t { Other, River, WideRiver, BeyondWetLimit, DryCliffRim };
    std::vector<RiverShoreCell> riverShoreStyle_;
    bool requiredRamp_ = false;
    std::vector<uint8_t> treeShoreDistance_;
    std::vector<uint8_t> decorativeTerrain_;
    // Water cut into raised land. Highway surveys use the live tile and datum
    // at these coordinates; ordinary lakes and waterfall channels keep their own plans.
    std::set<MapGenConnections::XY> plateauPondWater_;
    MapGenConnections::TerrainCells plannedPlateauBasinEdits_;
    std::map<MapGenConnections::XY, int> offshoreIslandFloors_;
    std::set<int> playableLakeIslands_;
    int decorativeHighlands_ = 0;
    int decorativePits_ = 0;
    std::set<std::vector<MapGenConnections::XY>> decorativePitOutlines_;
    int decorativeIslands_ = 0;

    // ---- [????] ?? / ?????? ----
    int cliffPieceFail_ = 0;      // ???????????(PlaceCliffs)
    int cliffFallbackUsed_ = 0;   // ????????????????
    int seamFixes_ = 0;           // ResolveTerrainSeams ??????/??
    int shorePieceFails_ = 0;     // ????????(?????? pass)

    // MapClass::InvalidCell sentinel: returned by CellAt when the requested
    // slot is null / out of range. Only MapCoords is meaningful (stamped with
    // the requested coords); the tile fields stay at their constructed values.
    MapCell   invalidCell_;

    // DisplayClass foundation-preview state (see FoundationPreviewState).
    FoundationPreviewState foundationPreview_;

    bool random25Flag_;    // RMG this[196] (byte 0x310): "deltas allowed"
                           // switch, rolled once with the main RNG at the
                           // end of the land pass (sub_599650 0x59a4cc:
                           // Random_w() < 0.25). Gates the river-mouth
                           // delta trigger (sub_59D510 0x59dcfc).
    int  baseLevel_;        // RMG this[195] = 4
    int  usedWaterCells_;   // RMG this[193]: water cells already spent against
                            // the river / lake budget. Grown by the river step
                            // count on success (sub_59D510 0x59e525) and read
                            // by the lake budget (sub_59C920 0x59c970, doc
                            // §6.1). Reset per map alongside baseLevel_.
    int  genCode_;          // RMG this[194]: generation code, ++ per successful
                            // patch; generators enter with 1; reset to 0 at the
                            // end of sub_598960 (0x5993b5)
    int  waterAmount_;      // RMG this[19]: water amount percent (0-100).
                            // Set from MapGenConfig::waterAmount, which the
                            // UI layer rolls per generation (sub_597260 @
                            // 0x597282: RandomRanged(0x82B0A8[landType],
                            // 0x82B0BC[landType]) with the UI randomizer
                            // this_pRandomizer - a different stream from
                            // dst_, so this roll never consumes generation
                            // RNG). A roll of 0 keeps LandType 3/4 all-land
                            // (sub_59C580 skipped, same as vanilla).
    std::vector<uint8_t> riverChannelMask_;
    std::vector<RiverCourse> riverCourses_;
    std::vector<std::vector<MapGenConnections::XY>> tributaryCourses_;
    std::set<MapGenConnections::XY> riverOpenWater_;
    RiverFallWitness riverFallWitness_{};
    std::vector<uint8_t> woodBridgeLandings_;
    // Water generation codes retained before region seeding reuses WorkCell.
    std::vector<int> waterSourceCodes_, lakeSourceCodes_;
    int seaWaterCode_ = -1;
    bool broadLake_ = false;
    std::vector<uint8_t> plateauWaterContactCells_;
    std::vector<PlateauWaterContact> plateauWaterContacts_;
    struct RiverBankRoute { MapGenConnections::XY lower, upper; };
    std::set<MapGenConnections::XY> OccupiedLandCells(const MapGenConnections::Snapshot& scene) const;
    void CheckTechAccess(const MapGenConnections::Snapshot& scene,
        const std::set<MapGenConnections::XY>& occupied, std::vector<MapGenConnections::Issue>& issues,
        std::set<MapGenConnections::XY>* reserved = nullptr, std::optional<StartingTravelRoutes>* prepared = nullptr) const;
    bool IsBuildableStartingSurface(const MapGenConnections::Snapshot& scene, const MapGenConnections::Cell& cell) const;
    bool HasClearStartingFootprint(const MapGenConnections::Snapshot& scene,
        const std::set<MapGenConnections::XY>& occupied, CellStruct start,
        MapGenConnections::XY* obstruction = nullptr, int withinArea = 0) const;
    void CheckStartingPointClearance(const MapGenConnections::Snapshot& scene,
        const std::set<MapGenConnections::XY>& occupied, std::vector<MapGenConnections::Issue>& issues) const;
    enum class DryCliffProfile { Standard, Ridge };
    MapGenerationResult GenerateMapAttempt(const MapGenConfig& cfg, const MapGenerationOptions& options,
        uint32_t requestedSeed, bool allowLateShoreRecovery,
        const MapGenConfig* waterLayout = nullptr,
        DryCliffProfile dryCliffProfile = DryCliffProfile::Standard);
    MapGenerationResult GenerateFlatFallback(MapGenConfig cfg, const MapGenerationOptions& options);
    std::vector<RiverBankRoute> ReserveRiverBankRoutes(std::vector<MapGenConnections::Issue>& issues);
    void ReservePeninsulaFloors(const MapGenConnections::Snapshot& scene);
    std::set<MapGenConnections::XY> protectedLandRouteCells_;
    struct ElevatedBridgeSite {
        MapGenConnections::Placement head;
        int direction;
        std::vector<MapGenConnections::Placement> removed, shoulders;
        bool refitDryFooting = false;
    };
    struct PlannedElevatedHighwaySpan {
        ElevatedBridgeSite first, last;
        int length, water;
        bool plateauPond;
    };
    struct HighwayGuide {
        bool alongX;
        int line, first, last;
        bool openFirst, openLast;
        int route = 0;
        std::vector<std::variant<LowBridgeSite, PlannedElevatedHighwaySpan>> crossings;
    };
    struct HighwayConstruction {
        MapGenConnections::Snapshot terrain;
        std::optional<MapGenConnections::Audit> audit;
        std::set<MapGenConnections::XY> protectedPaving, workMarks;
        std::vector<CellStruct> bridges;
        std::vector<HighwayGuide> guides;
        bool surveyLandings = false;
        bool pendingBendSpacing = false;
    };
    struct HighwayBridgeDraft {
        const MapGenConnections::Snapshot& terrain;
        ElevatedBridgeHeads heads;
        HighwayConstruction& construction;
    };
    bool PlanEngineeredHighwayTrunk(RegionalContourPlan& contours);
    bool PlanWetHighwayWithBanks(const MapGenConnections::Snapshot& scene, HighwayConstruction& construction);
    bool PlacePreferredElevatedHighway(const HighwayBridgePlan* engineered = nullptr, bool dryOnly = false,
        const MapGenConnections::Snapshot* planningTerrain = nullptr, HighwayOpeningFits* openingFits = nullptr,
        const HighwayBridgeDraft* preparedBanks = nullptr, HighwayConstruction* regional = nullptr);
    bool PublishHighwayConstruction(HighwayConstruction&& construction, HighwayConstruction* draft = nullptr,
                                    RegionalContourPlan* contours = nullptr);
    bool PublishRegionalHighwayConstruction(const MapGenConnections::Snapshot& source,
        HighwayConstruction&& construction, RegionalContourPlan& contours);
    void AuditFrozenHighwayPaving(const MapGenConnections::Snapshot& catalogue,
                                  std::vector<MapGenConnections::Issue>& issues) const;
    std::vector<HighwayGuide> highwayGuides_;
    std::vector<HighwayGuide> elevatedHighwayGuides_;
    std::set<MapGenConnections::XY> highwayTerrainReservation_;
    std::vector<MapGenConnections::XY> frozenHighwayPaving_;
    std::shared_ptr<const MapGenConnections::TerrainReservations> frozenTerrainReservations_;
    bool protectPavedHighwayShoulders_ = false;
    struct ElevatedBridgeLayout {
        int a, b, length, rank, water;
        std::pair<const PlateauWaterContact*, const PlateauWaterContact*> banks;
        bool plateauPond = false;
    };
    struct ElevatedBridgeSurvey {
        std::vector<ElevatedBridgeSite> sites;
        std::vector<ElevatedBridgeLayout> layouts;
    };
    struct HighwayIntent {
        MapGenConnections::XY center;
        bool alongX;
        int width;
        bool through = false;
        int centerWidth = 0;
        bool crossPlateauPond = false;
        bool crossDryViaduct = false;
        bool crossRiverValley = false;
        std::optional<MapGenHighways::HighwayRun> lakeCrossing;
        // Island-wide trunk. Both playable ends must serve this landmass.
        int sourceIsland = 0;
    };
    std::array<HighwayIntent,2> DrawHighwayIntents() const;
    bool PlaceCentralHighway(const MapGenConnections::Snapshot& scene, HighwayOpeningFits& openingFits, bool requireThrough);
    struct HighwayGradeFitMemo;
    struct HighwayRouteSurvey {
        struct Ground { int16_t level; int8_t slope, gradeLevel; };
        struct CapGeometry {
            std::optional<std::vector<MapGenHighways::HighwayRun>> runs;
            std::optional<std::vector<std::array<MapGenConnections::BridgeRepairEnd,2>>> bridges;
        };
        std::optional<std::vector<LowBridgeSite>> lowBridges;
        LowBridgeAnchorSurvey lowBridgeAnchors;
        std::shared_ptr<HighwayGradeFitMemo> corridorGrades;
        std::vector<int8_t> shoreLevels;
        std::vector<Ground> ground;
        std::shared_ptr<const HighwayGradeFootprints> gradeFootprints;
        std::optional<std::vector<int>> clippedExitRows;
        std::map<MapGenConnections::XY,size_t> roadNetwork;
        std::optional<size_t> networkCount;
        std::optional<std::vector<MapGenConnections::XY>> capOrigins;
        std::map<std::pair<MapGenConnections::XY,int>,CapGeometry> capGeometry;
        std::optional<std::vector<MapGenConnections::NativeDirectionRun>> cliffRuns;
        std::optional<std::set<MapGenConnections::XY>> upperAccess;
        int accessProofs = 0;
        std::map<std::tuple<MapGenConnections::XY,int,MapGenConnections::XY,int,int>,
            std::optional<MapGenConnections::TerrainCells::Entries>> capGrades;
    };
    bool PlacePlannedHighway(const MapGenConnections::Snapshot& scene, const ElevatedBridgeSurvey& survey,
        const HighwayOpenEnd* openEnd = nullptr, bool additionalCrossing = false,
        bool requireCore = false, const HighwayIntent* intent = nullptr, bool joinOnly = false,
        MapGenConnections::Snapshot* joinedDraft = nullptr, const std::set<MapGenConnections::XY>* joinTargets = nullptr,
        HighwayConstruction* construction = nullptr, HighwayOpeningFits* openingFits = nullptr,
        HighwayRouteSurvey* sharedSurvey = nullptr, const std::atomic_bool* cancelled = nullptr);
    void JoinConnectedHighways(MapGenConnections::Snapshot& scene, ElevatedBridgeSurvey& survey,HighwayOpeningFits& openingFits);
    std::vector<HighwayOpenEnd> SurveyHighwayEnds(const MapGenConnections::Snapshot& terrain) const;
    bool PlanHighwayDeparture(MapGenConnections::Snapshot& scene, ElevatedBridgeSurvey& survey,
        HighwayRouteSurvey& draftSurvey, std::shared_ptr<HighwayOpeningFits>& openingFits,
        const HighwayOpenEnd& departure, HighwayConstruction& completed, const std::atomic_bool* cancelled = nullptr);
    void DemoteIsolatedIslandHighways(MapGenConnections::Snapshot& scene,
        std::set<MapGenConnections::XY>& changed) const;
    bool StageDryValleyRelay(const MapGenConnections::Snapshot& scene,
        const ElevatedBridgeSite& first, const ElevatedBridgeSite& last, int preferredBendStation,
        MapGenConnections::Snapshot& staged, std::vector<MapGenConnections::XY>& centers,
        bool onPlannedHeightField = false) const;
    enum class HighwayWaterContinuation { Travel, RegionalPlan, DecorativeExitPlan };
    bool ContinueHighwayOverWater(const MapGenConnections::Snapshot& scene, const ElevatedBridgeSurvey& survey,
        const HighwayOpenEnd& openEnd, const ElevatedBridgeSite* approachHead = nullptr, HighwayConstruction* draft = nullptr,
        LowBridgeAnchorSurvey* anchorSurvey = nullptr, HighwayWaterContinuation mode = HighwayWaterContinuation::Travel);
    bool RaiseHighwayCoastApproach(const MapGenConnections::Snapshot& scene,const ElevatedBridgeSurvey& survey,
        const HighwayOpenEnd& openEnd, HighwayConstruction* draft = nullptr,
        HighwayWaterContinuation mode = HighwayWaterContinuation::Travel);
    bool ContinueHighwayOverLowBridge(const MapGenConnections::Snapshot& scene, const HighwayOpenEnd& openEnd,
        bool allowLanding = false, HighwayConstruction* draft = nullptr, LowBridgeAnchorSurvey* anchorSurvey = nullptr,
        bool regionalHeightField = false);
    bool ContinueHighwayAlongOpenGround(const MapGenConnections::Snapshot& scene, const HighwayOpenEnd& end,
        HighwayConstruction* draft = nullptr);
    bool StageHighwayDeparture(const MapGenConnections::Snapshot& scene,const HighwayOpenEnd& end,
        MapGenConnections::Snapshot& staged,int rows = 0) const;
    ElevatedBridgeSurvey SurveyElevatedBridges(const MapGenConnections::Snapshot& scene,
        const std::vector<MapGenConnections::Placement>& images, bool pave, bool pairSites = true,
        const StartingAreaPlan* plannedStarts = nullptr, bool decorative = false) const;
    bool StageElevatedHeads(const MapGenConnections::Snapshot& scene,
        const std::vector<const ElevatedBridgeSite*>& sites, MapGenConnections::Snapshot& trial) const;
    bool StageElevatedBridge(const MapGenConnections::Snapshot& scene, const ElevatedBridgeSite& a,
        const ElevatedBridgeSite& b, int length, bool pave, MapGenConnections::Snapshot& staged) const;
    enum class WoodBridgeFit { Accepted, Footprint, Connections, Visibility };
    WoodBridgeFit ProveElevatedWoodBridge(const MapGenConnections::Snapshot& scene,
        const ElevatedBridgeSurvey& survey, const ElevatedBridgeLayout& layout,
        MapGenConnections::Snapshot& staged, std::set<MapGenConnections::XY>& bankRoute) const;
    bool RepairElevatedBridgeShoulders(MapGenConnections::Snapshot& scene, MapGenConnections::Audit& audit,
        const std::vector<const ElevatedBridgeSite*>& sites) const;
    std::vector<uint8_t> ordinaryPlateauCells_;
    struct OrdinaryFusionShoulder { int x, y, intoX, intoY, level, halfWidth; bool lake; };
    std::vector<OrdinaryFusionShoulder> ordinaryFusionShoulders_;
    bool plateauWaterContactsAssembled_ = false;
    bool plateauWaterContactAnchorsFixed_ = false;
    bool highwayAnchorsBeforeCliffs_ = false;
    // Valid between shoreline preparation and successful terrain assembly.
    struct RegionStageCheckpoint {
        std::vector<MapCell> cells;
        std::vector<WorkCell> work;
        std::vector<uint8_t> decoration, shoreStyle;
        std::set<MapGenConnections::XY> plateauPondWater;
        R250Random rng, globalRng;
        RiverFallWitness waterfallChain;
        std::vector<PlateauWaterContact> waterContactsBeforeFusion;
        std::vector<CellStruct> bridges;
        std::vector<uint8_t> bridgeLandings;
        std::vector<HighwayGuide> elevatedHighways;
        std::set<MapGenConnections::XY> landRoutes, highwayReservation, scenicDecks;
        std::vector<MapGenConnections::XY> highwayPaving;
        std::shared_ptr<const MapGenConnections::TerrainReservations> terrainReservations;
        bool fixedHighwayAnchors = false;
        bool fixedWaterContactAnchors = false;
        // Indexed like workCells_. Recomputed after each layout normalizes
        // its datum, since the ceiling is relative to the actual bridge grade.
        std::vector<uint8_t> viewHeightLimits;
        int base = 0, cliffFailures = 0, cliffFallbacks = 0, seamFixes = 0;
        int waterCells = 0, basins = 0;
    };
    RegionStageCheckpoint beforeRegions_;
    struct RegionRampCheckpoint {
        RegionStageCheckpoint heightField;
        std::vector<MapRegion> regions;
        std::vector<PlateauWaterContact> contacts;
        std::vector<uint8_t> contactCells, ordinaryPlateau;
        std::vector<OrdinaryFusionShoulder> fusionShoulders;
        std::vector<CellStruct> cliffExits;
        std::vector<PlacedRamp> ramps;
        std::vector<RampTransaction> rampEdits;
        int nextRegion = 0;
        bool contactsAssembled = false;
    };
    int regionStageAttempt_ = 0;
    bool fixedWaterReservationRejected_ = false;
    DryCliffProfile dryCliffProfile_ = DryCliffProfile::Ridge;
    bool triedDryCliffRidge_ = false;
    bool AssembleRegionTerrain(MapGenConnections::Audit& rejected, bool allowBentBanks,
        bool* plannedBend = nullptr, bool reuseWaterContacts = false, RegionRampCheckpoint* rampCheckpoint = nullptr);
    bool FinishRegionalRoadNetwork();
    void RestoreRegionStageCheckpoint();
    void CaptureRegionHeightField(RegionStageCheckpoint& checkpoint) const;
    void RestoreRegionHeightField(const RegionStageCheckpoint& checkpoint);
    void CaptureRegionRampCheckpoint(RegionRampCheckpoint& checkpoint) const;
    void RestoreRegionRampCheckpoint(const RegionRampCheckpoint& checkpoint);
    bool ReuseRegionWaterContacts();
    void PlanPlateauWaterContactFusions(MapGenConnections::Snapshot& scene,
                                       std::vector<PlateauWaterContact>& contacts);
    static std::set<int> ReadRiverBankSections(const MapGenConnections::Snapshot& scene,
                                                const PlateauWaterContact& contact);
    bool CheckPlateauWaterContacts(const MapGenConnections::Snapshot& scene,
                                  const std::vector<PlateauWaterContact>& contacts,
                                  const char* phase = nullptr, MapGenConnections::XY* failed = nullptr,
                                  std::optional<MapGenConnections::Audit>* sceneAudit = nullptr,
                                  std::map<int,std::vector<int>>* waterComponents = nullptr,
                                  const std::vector<MapGenConnections::Placement>* wallImages = nullptr) const;
    int  plannedRiverPaths_ = 0; // Internal QA metadata; not part of map files.
    int  plannedLakes_ = 0;
    // ---- ???? -----------------------------------------------------------
    // ????(.map/.yrm)???? radar_preview.png ?????,????
    // ???????????????? = exe ?????,SetOutputDir ???
    std::wstring outputDir_;
    // DiagLog ?????,???? this->outputDir_,???????????
    // ??,SetOutputDir ???????????? SetOutputDir ????,
    // DiagLog ???? exe ??????
    static std::wstring s_diagDir_;

    // ---- theater tile-family indices (IsometricTileTypeClass::ReadINI) ----
    // All of these come from [General] keys of the theater INI; LoadTheaterTiles
    // turns each key (a TileSet SECTION NUMBER) into the running tile count at
    // that section - see its comment in MapGenRiver.cpp:
    //   waterTileIndex_          <- WaterSet           nIdx   @0xAA0738
    //   shoreTileIndex_          <- CliffSet           @0xAA1020 (40 wide)
    //   greenTileIndex_          <- GreenTile          @0xAA0E18
    //   clearToGreenLatIndex_    <- ClearToGreenLat    @0xAA0748 (16 wide)
    //   waterCliffsIndex_        <- WaterCliffs        (Cliff/Water pieces)
    //   destroyableCliffsIndex_  <- DestroyableCliffs
    //   shorePieces_             <- ShorePieces        nIdx_4 @0xABAD28
    //   waterFamily4Base_[0..3]  <- WaterfallEast / West / South / North
    int  waterTileIndex_;          // WaterSet: base tile of the water group
    int  shoreTileIndex_;          // CliffSet: base of the cliff family (40 wide)
    int  greenTileIndex_;          // game global dword_AA0E18 (IDB name
                                   // IsoTileTypeIndex_1): base of the GreenTile
                                   // ground set - the tile sub_59D510 (0x59e301)
                                   // and sub_59C920 (0x59d395) stamp on the cells
                                   // still sitting on 0 / 0xFFFF, and the tile
                                   // sub_59B740 fills the leftover placeholders
                                   // next to green ground with
    int  clearToGreenLatIndex_;    // game global dword_AA0748: base of the 16-wide
                                   // ClearToGreenLat transition set
                                   // (sub_4867B0's second branch)
    int  waterCliffsIndex_;        // WaterCliffs: Cliff/Water pieces (28 wide)
    int  destroyableCliffsIndex_;  // DestroyableCliffs (2 wide)
    int  cliffRampsIndex_;         // CliffRamps (20 wide)
    int  waterCavesIndex_;         // WaterCaves (4 wide)
    int  bridgeSetIndex_;          // BridgeSet (16 wide)
    int  woodBridgeSetIndex_;      // WoodBridgeSet (16 wide)
    int  waterFamily4Base_[4];     // the four 4-wide waterfall families, in
                                   // sub_4865D0's test order (East, West, South,
                                   // North)
    int  rampBaseIndex_;           // game global IsoTileTypeIndex_2 @0xABC1D8:
                                   // the [General] key "RampBase" family base.
                                   // sub_593AF0 stamps rampBaseIndex_ + 0 / + 3 /
                                   // + 7 for the three ramp bands.
                                   // The theater INI resolves it to the tile set
                                   // whose SetName is "Ramps" and whose FileName is
                                   // "slope": RampBase = 9 -> [TileSet0009] slope,
                                   // TilesInSet 20 (temperat.ini / temperatmd.ini),
                                   // so the three bands stay inside the family.
    int  slopeSetPiecesIndex_;     // game global dword_ABC1F8: the [General] key
                                   // "SlopeSetPieces" family base. sub_593AF0 puts
                                   // its 2 x 2 pieces at + 1 and + 7 through
                                   // sub_5A6C10.
                                   // SlopeSetPieces = 25 -> [TileSet0025], SetName
                                   // "Slope Set Pieces", FileName "RAMP",
                                   // TilesInSet 10 (= the rmpx01..10 art).
                                   // NOTE the crossed naming: the family named
                                   // "Ramps" is file-named "slope" and the family
                                   // named "Slope Set Pieces" is file-named "RAMP".
    int  pavedRoadsIndex_;         // game global dword_ABBEC8: base of the
                                   // [General] key "PavedRoads" family (15 wide,
                                   // sub_4866D0). sub_58F2C0 stamps + 9 / + 10 /
                                   // + 12 / + 13 through sub_5A6C10.
    int  pavedRoadEndsIndex_;      // game global dword_ABBEC4: base of the
                                   // [General] key "PavedRoadEnds" family
                                   // (4 wide, sub_4866F0). sub_58F2C0 stamps
                                   // + 0 / + 1 / + 2 / + 3.
    int  miscPaveTileIndex_;       // game global dword_AA10A4: base of the
                                   // [General] key "MiscPaveTile" family
                                   // (14 wide, sub_486650) - accepted by
                                   // sub_5A7250 / sub_5A7440 as a valid cell.
    int  paveTileIndex_;           // game global dword_ABC2B0: base of the
                                   // [General] key "PaveTile" family
                                   // (16 wide, sub_486670) - accepted by
                                   // sub_5A7250 / sub_5A7440 as a valid cell.

    // ---- theater shore-tile data (IsometricTileTypeClass::ReadINI) ----
    int        shorePieces_;          // game global dword_ABAD28: base index
                                      // of the shore tile group (the [General]
                                      // key "ShorePieces"); valid shore
                                      // variants are shorePieces_ + (0..41).
    CellStruct shoreAnchor_[42];      // game global table word_ABDB64: paired
                                      // int16 X/Y anchor offsets indexed by
                                      // the shore variant n12. All {0,0} in
                                      // the static image; filled at runtime.
    // ---- Recalculating cell attributes (0x598E1F) ----
    // The overlay type table indexed by OverlayTypeIndex - the port's stand-in
    // for OverlayTypeClass::Array. Filled by LoadOverlayTypes (MapGenRecalc.cpp).
    std::vector<OverlayTypeInfo> overlayTypes_;

    // The two parallel cell-attribute arrays MouseClass::Instance keeps, both
    // addressed through PassabilityIndex (sub_56D3F0). Sized like the work
    // array; the second one records the level only.
    std::vector<CellLevelPassability> levelAndPassability_;
    std::vector<int>                  levelAndPassability2_;

    // Per-tile TMP cell attributes, indexed by tile index; an empty entry means
    // the loader found no art for that tile. Filled by LoadTileCellAttrs.
    std::vector<std::vector<TileCellAttr> > tileCellAttrs_;

    // GroundType::Array - indexed by LandType. Filled by LoadGroundTypes.
    std::vector<GroundTypeInfo> groundTypes_;

    // RulesClass::Instance->CliffBackImpassability (rules INI [General]). The
    // shipped value is 2; only 2 rewrites a floor to LandType_Rock.
    int cliffBackImpassability_;

    // The buildings the generator places, in the order it places them. See
    // MapStructure: this is the "B route" stand-in for a live object system, and
    // the source the .map [Structures] section will read.
    std::vector<MapStructure> structures_;

    // The terrain objects the generator places (so far only the ore decoration
    // trees of sub_5A28C0) - the source the .map [Terrain] section will read.
    // See MapTerrainObject.
    std::vector<MapTerrainObject> terrainObjects_;

    // ---- the starting-point ledger (route B for ScenarioClass) -------------
    // The vanilla writes three places; the port records the same information
    // here instead:
    //   waypoints_          ScenarioClass::Waypoints (+0x632): the packed coords
    //                       per waypoint index, 702 entries. Written by
    //                       StampStartingPointCells with the same store
    //                       sub_68BF50 does, read back the way
    //                       ScenarioClass::GetWaypointCoords does.
    //   startingPoints_     the ledger the .map writer reads - see
    //                       StartingPointRecord.
    //   startingPointCount_ how many starting points were stamped, i.e. the
    //                       running offset sub_594B50 ends on. sub_5A1FB0 loops
    //                       over this many waypoints (vanilla reads the count
    //                       from MapClass+0x50, which the port has no field for).
    // Deliberately not modelled: sub_58B820, the publish step sub_594B50 ends on
    // (the only call site is 0x594EE3). It fills the instance's starting-point
    // tables - dword_ABE304 / dword_ABE328 / dword_ABE32C = this[203] / [212] /
    // [213] - and the SCENARIO's NumberStartingPoints / waypoint arrays /
    // StartX / StartY / Width / Height, taking the coords from the waypoints and
    // the extents from a whole-map scan of the usable area's pixel box
    // (sub_6D62E0). None of it is cell data, and every reader of those fields is
    // either the RMG dialog (sub_596300) or a UI helper (sub_58BB00 - reached
    // only from sub_5E7EB0 - and sub_58BB30, reached from sub_5E66F0 /
    // sub_5E74E0 / sub_5ED5A0 / sub_6AE6E0); no RMG stage reads them, so the
    // port keeps its own waypoints_ / startingPoints_ ledger instead.
    // (dword_ABE300 is 0: sub_58B6D0 is its only writer and stores 0.)
    std::vector<CellStruct>          waypoints_;
    std::vector<StartingPointRecord> startingPoints_;
    int                              startingPointCount_;

    // The scored catalogue filled by LoadNeutralTechBuildings.
    std::vector<NeutralTechBuilding> neutralTechBuildings_;

    // Rules INI [Countries] in index order, with each country's Color - the
    // [Houses] / [<country>] pairs the multiplayer .yrm layout writes. Filled by
    // LoadMultiplayerHouses (see MultiplayerHouse).
    std::vector<MultiplayerHouse> multiplayerHouses_;

    // MapClass::MovementZones - thirteen cost tables (YRpp declares
    // `void* MovementZones[13]`), indexed by a cell's ZoneArrayIndex. Rebuilt by
    // RebuildMoveZones (sub_56C510). sub_594B50 only ever reaches the five it
    // picks from (3 x Amphibious, 2 x Normal).
    std::vector<int> movementZones_[13];

    // The thirteen passability tables sub_56C510 builds at its tail: for each
    // CellPassability value, whether the zone is walkable. Static source data.
    std::vector<uint8_t> zonePassability_[13];

    // MapClass::ZoneConnections - the table sub_56CB90 records "these two zones
    // touch" pairs into. The key is (zone & 0xF) | (otherZone << 4), so the
    // table has 256 entries; each holds the partners recorded for that key.
    // Vanilla's entry is a VectorClass<unsigned long> that stores every key
    // twice; the port keeps one copy, since the only uses are "already there?"
    // and "append".
    std::vector<int> zoneConnections_[256];

    // sub_56CB90's scratch "last partner recorded" global (dword_ABDE8C).
    int lastRecordedZone_;

    // The per-cell passability the zone rebuild reads BEFORE it floods over
    // levelAndPassability_ (vanilla's VectorClass<PassabilityType>). The walk
    // overwrites CellPassability with the zone number, so the original values
    // are kept here for the thirteen passability tables built at the tail.
    std::vector<uint8_t> passabilityCopy_;

    // Per zone: the passability its seed cell had. The thirteen tables at the
    // tail look this up as `kZonePassability[type][zonePassability_value]`.
    std::vector<uint8_t> zonePassabilityValue_;

    // TiberiumClass::Array. Filled by LoadTiberiums.
    std::vector<TiberiumInfo> tiberiums_;

    // ---- the rest of the theater [General] tile-family bases ----
    // LoadTheaterTiles reads every one of these; SetupLAT (sub_47CA80) uses the
    // subset it needs. Names follow the INI keys, and the comments give the game
    // global each one mirrors.
    int rampSmoothIndex_;         // RampSmooth        0xAA1058
    int mmRampBaseIndex_;         // MMRampBase        0xAA109C
    int clearTileIndex_;          // ClearTile         0xAA10B0
    int roughTileIndex_;          // RoughTile         0xABC2B8
    int sandTileIndex_;           // SandTile          0xABB104
    int clearToRoughLatIndex_;    // ClearToRoughLat   0xAA1134
    int clearToSandLatIndex_;     // ClearToSandLat    0xAA0E24
    int clearToPaveLatIndex_;     // ClearToPaveLat    0xAA10A8
    int heightBaseIndex_;         // HeightBase        0xAA0744
    int blackTileIndex_;          // BlackTile         0xABC2CC
    int slopeSetPieces2Index_;    // SlopeSetPieces2   0xAA1098
    int monorailSlopesIndex_;     // MonorailSlopes    0xAA1024
    int tunnelsIndex_;            // Tunnels           0xAA1054
    int trackTunnelsIndex_;       // TrackTunnels      0xABB108
    int dirtTunnelsIndex_;        // DirtTunnels       0xAA10B4
    int dirtTrackTunnelsIndex_;   // DirtTrackTunnels  0xABAD2C
    int mediansIndex_;            // Medians           0xAA0E20
    int roughGroundIndex_;        // RoughGround       0xAA0E1C
    int dirtRoadJunctionIndex_;   // DirtRoadJunction  0xABAD20
    int dirtRoadCurveIndex_;      // DirtRoadCurve     0xABC1D4
    int dirtRoadStraightIndex_;   // DirtRoadStraight  0xAA10AC
    int pavedRoadSlopesIndex_;    // PavedRoadSlopes   0xAA1094
    int dirtRoadSlopesIndex_;     // DirtRoadSlopes    0xABBEC0
    int rocksIndex_;              // Rocks             0xABB10C
    int waterBridgeIndex_;        // WaterBridge       0xAA1090

    int        currentBuildingType_;  // MouseClass::Instance.CurrentBuildingType:
                                      // the isotile index currently selected
                                      // for placement - set by SelectShoreTile,
                                      // consumed by PlaceIsoTile.

    // Per-footprint-cell results of the PlaceCliffs CliffSet stamps, consumed
    // once by RepairCliffPieces after CorrectCliffTiles.
    std::vector<CliffStampOutcome> cliffStamps_;
    // Immutable terrain while stamping: raised walls and cliff feet must not
    // hide the high ground needed by a neighbouring/lower cliff.
    std::vector<int> cliffGroundLevels_;
};

// sub_4CADE0 - the game's table-based atan. Uses the exact flt_8610B4 float
// bits (MapGenAtanTable.h); std::atan differs by 1-14 float ULP and desyncs the
// region-growth and river-shore geometry.
double TableAtan(double x);
