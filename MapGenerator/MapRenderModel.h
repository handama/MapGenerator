#pragma once
// ============================================================================
// MapRenderModel.h - shared data model for the FA2sp-faithful map renderer.
//
// Two halves of the implementation meet here:
//   * the "data in" side  (assets: MIX/TMP/SHP/PAL/INI, theatre tile table,
//     .yrm loader) - fills MapModel / TileSetDb / ImageStore;
//   * the "pixels out" side (software blitters ported from FA2sp
//     Ext/CIsoView/Body.Blit.cpp, draw order from Body.DrawObjects.cpp,
//     palettes/lighting from Miscs/Palettes.cpp) - reads them.
//
// Everything here mirrors the FinalAlert2YR.dat structures FA2sp draws from,
// with the engine-only pieces replaced by plain containers. See
// the renderer design note under docs/ for the derivation and the pixel-exactness invariants.
// ============================================================================

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace mrender
{
// ---------------------------------------------------------------------------
// Colours and palettes (FA2pp\CPalette.h)
// ---------------------------------------------------------------------------
struct Bgr
{
    uint8_t B = 0, G = 0, R = 0, Zero = 0;
};

// RGBClass is R,G,B order - NOT the same as Bgr.
struct Rgb
{
    uint8_t R = 0, G = 0, B = 0;
};

struct Palette
{
    Bgr Data[256];
};

// ---------------------------------------------------------------------------
// Per-row valid pixel span; an empty row is {FullWidth - 1, 0}.
// ---------------------------------------------------------------------------
struct ValidRange
{
    int16_t First = 0;
    int16_t Last = 0;
};

// ---------------------------------------------------------------------------
// IndexedImage - the FA2sp ImageDataClassSafe equivalent.
//   8-bit palette indices, row-major, stride == FullWidth, index 0 transparent.
// ---------------------------------------------------------------------------
class IndexedImage
{
public:
    std::vector<uint8_t> pixels;        // FullWidth * FullHeight
    std::vector<uint8_t> opacity;       // optional per-pixel alpha, same size
    std::vector<ValidRange> ranges;     // FullHeight entries
    const Palette* palette = nullptr;

    int16_t validX = 0, validY = 0;
    int16_t validWidth = 0, validHeight = 0;
    int16_t fullWidth = 0, fullHeight = 0;

    // Frame count of the SHP this image came from (0 for TMP blocks and for
    // anything not loaded through LoadShpFrame).  The shadow image of a frame
    // is frame + frameCount/2 of the same file, so the value is needed at
    // blit time; LoadShpFrame fills it in.
    int16_t frameCount = 0;
    // The frame index this image was loaded for.
    int16_t frameIndex = 0;

    struct Clip
    {
        int16_t fullWidth = 0;
        int16_t leftOffset = 0;
    } clip;

    bool empty = true;

    bool Visible() const { return !pixels.empty() && !empty; }
    bool Valid() const { return !pixels.empty(); }

    // Recomputes ranges/validX/validY/validWidth/validHeight/empty from pixels.
    // Mirror of CLoadingExt::SetImageDataSafe + SetValidBufferSafe.
    void Rebuild();
};

// ---------------------------------------------------------------------------
// Tile art (FA2pp\CTileTypeClass.h)
// ---------------------------------------------------------------------------
class TileBlock
{
public:
    bool hasValidImage = false;
    std::shared_ptr<std::vector<uint8_t>> image;   // BlockWidth * BlockHeight
    std::shared_ptr<std::vector<ValidRange>> ranges;

    int16_t blockWidth = 0, blockHeight = 0;
    int16_t xMinusExX = 0, yMinusExY = 0;
    uint8_t height = 0;
    uint8_t rampType = 0;
    int terrainType = 0;
    int terrainTypeAlt = 0;
    Bgr radarLeft, radarRight;
};

struct TileType
{
    int tileSet = 0;
    std::vector<TileBlock> blocks;
    int tileBlockCount = 0;
    int16_t height = 0, width = 0;
    int allowTiberium = 0;
    int allowToPlace = 1;
    int morphable = 0;
    bool isHidden = false;
    int nonMarbleMadness = 0;
    int frameModeIndex = -1;       // 0xFFFF == none

    std::vector<std::shared_ptr<TileType>> altTypes;
};

// Theatre tile database, indexed by the absolute tile index.
class TileSetDb
{
public:
    std::vector<TileType> tiles;
    std::vector<int> tileSetStarts;                       // [set] -> first tile index
    std::unordered_map<int, const Palette*> tileSetPalettes;  // key = TileSet section

    int TileDataCount() const { return static_cast<int>(tiles.size()); }
    const Palette* PaletteForSet(int set) const;
};

// ---------------------------------------------------------------------------
// Map cells (FA2pp\CMapData.h CellClass subset the renderer reads)
// ---------------------------------------------------------------------------
struct BaseNode
{
    int buildingId = -1;
    int basenodeId = -1;
    int house = -1;
};

struct Cell
{
    int16_t unit = -1;
    int16_t infantry[3] = { -1, -1, -1 };
    int16_t aircraft = -1;
    int16_t structure = -1;
    int16_t terrain = -1;
    int16_t smudge = -1;
    int16_t waypoint = -1;
    int16_t cellTag = -1;

    uint8_t overlay = 0xFF;        // 0xFF == none (engine keeps 0xFFFF in NewOverlay)
    uint8_t overlayData = 0;

    uint16_t tileIndex = 0;
    uint16_t tileIndexHiPart = 0;
    uint8_t tileSubIndex = 0;
    uint8_t height = 0;
    uint8_t iceGrowth = 0;

    struct Flags
    {
        uint8_t notValidCell : 1;
        uint8_t isHiddenCell : 1;
        uint8_t redrawTerrain : 1;
        uint8_t cliffHack : 1;
        uint8_t altIndex : 4;
    } flag;

    BaseNode baseNode;

    // Full absolute tile index the engine keeps in IsoTileTypeIndex.
    int IsoTileTypeIndex() const { return static_cast<int>(tileIndex) + (static_cast<int>(tileIndexHiPart) << 16); }
};

// ---------------------------------------------------------------------------
// Map objects
// ---------------------------------------------------------------------------
struct BuildingRecord       // [Structures]
{
    std::string typeId;
    int house = -1;            // resolved COLORREF colour
    int x = 0, y = 0;
    int facing = 0;
    int strength = 256;
    int powerUpCount = 0;
    int powerUps[3] = { -1, -1, -1 };
    bool poweredOn = true;
};

struct UnitRecord           // [Units] and [Aircraft] (same shape)
{
    std::string typeId;
    int house = -1;
    int x = 0, y = 0;
    int facing = 0;
    int health = 256;
    std::string status;         // "Unload" = deployed
    std::string isAboveGround;  // "1" = on a bridge
    int veterancy = 0;
};

struct InfantryRecord       // [Infantry]
{
    std::string typeId;
    int house = -1;
    int x = 0, y = 0;
    int facing = 0;
    int health = 256;
    int subCell = 0;
    std::string status;
    std::string isAboveGround;
    int veterancy = 0;
};

struct TerrainRecord        // [Terrain]
{
    std::string typeId;
    int x = 0, y = 0;
};

struct SmudgeRecord         // [Smudge]
{
    std::string typeId;
    int x = 0, y = 0;
};

struct Lighting
{
    float red = 1.0f, green = 1.0f, blue = 1.0f;
    float ground = 0.0f, ambient = 1.0f, level = 0.0f;
    bool enabled = false;       // false == LightingStruct::NoLighting

    // The other two FA2sp lighting presets (the renderer dialog's 31002/31003
    // sets, read from the same [Lighting] section with the Ion*/Dominator*
    // keys).  PickLighting() below selects one.
    float ionRed = 1.0f, ionGreen = 1.0f, ionBlue = 0.5f;
    float ionGround = 0.008f, ionAmbient = 1.0f, ionLevel = 0.087f;
    float dominatorRed = 1.0f, dominatorGreen = 1.0f, dominatorBlue = 0.5f;
    float dominatorGround = 0.008f, dominatorAmbient = 1.0f, dominatorLevel = 0.087f;
};

// ---------------------------------------------------------------------------
// MapModel - everything the renderer needs about one map.
// ---------------------------------------------------------------------------
class MapModel
{
public:
    int width = 0;              // [Map] Size width   (editor "Size.Width")
    int height = 0;             // [Map] Size height
    int wph = 0;                // width + height, the CellDatas stride

    int localLeft = 0, localTop = 0, localWidth = 0, localHeight = 0;
    std::string theater;         // e.g. "URBAN"

    std::vector<Cell> cells;     // wph * wph, index = x + y * wph

    std::vector<BuildingRecord> buildings;
    std::vector<UnitRecord> units;
    std::vector<UnitRecord> aircraft;
    std::vector<InfantryRecord> infantry;
    std::vector<TerrainRecord> terrains;
    std::vector<SmudgeRecord> smudges;

    Lighting lighting;

    Cell* At(int x, int y)
    {
        if (!InCellArray(x, y))
            return nullptr;
        return &cells[static_cast<size_t>(x) + static_cast<size_t>(y) * static_cast<size_t>(wph)];
    }
    const Cell* At(int x, int y) const
    {
        if (!InCellArray(x, y))
            return nullptr;
        return &cells[static_cast<size_t>(x) + static_cast<size_t>(y) * static_cast<size_t>(wph)];
    }
    int CoordIndex(int x, int y) const { return x + y * wph; }

    // CMapData::IsCoordInMap - note the strict > 0.
    bool IsCoordInMap(int x, int y) const
    {
        if (x <= 0 || y <= 0)
            return false;
        const int sum = x + y;
        if (sum <= width || sum > width + 2 * height)
            return false;
        if (y >= width && x <= y - width)
            return false;
        if (x >= width && x >= y + width)
            return false;
        return true;
    }

private:
    bool InCellArray(int x, int y) const
    {
        return x >= 0 && y >= 0 && x < wph && y < wph;
    }
};

// ---------------------------------------------------------------------------
// Rules/art data the object drawing needs. Values are the FA2sp defaults when
// the INI has no such key.
// ---------------------------------------------------------------------------
struct ObjectRules
{
    float conditionYellow = 0.5f;
    float conditionRed = 0.25f;
    float extraUnitLight = 0.2f;
    float extraInfantryLight = 0.2f;
    float extraAircraftLight = 0.2f;
};

// ---------------------------------------------------------------------------
// Render options (the CMapRendererDlg flags)
// ---------------------------------------------------------------------------
enum class RendererLighting : int
{
    Current = 0,
    None = 1,
    Normal = 2,
    LightningStorm = 3,
    Dominator = 4,
};

struct RenderOptions
{
    std::wstring mapPath;        // input .yrm / .map
    std::wstring outputPng;      // output
    std::wstring exeDir;         // FinalAlert2YR.dat's folder (asset root)
    std::wstring gameRoot;       // game install (ra2.mix's folder); empty = from FinalAlert.ini

    // Optional first-chance asset directories for callers whose data lives next
    // to the generator instead of in the game install (the RMG tree keeps
    // rulesmd/temperatmd.ini in MapGenerator\ (the INI folder) and the loose TMPs in
    // MapGenerator\ (the tile-art folder)).  Empty => unchanged behaviour.
    // UTF-8/ANSI narrow paths, matching how the CLI parses its arguments.
    std::string iniDir;          // theatre/rules INIs and their fa2extra_ overlays
    std::string tileArtDir;      // TMP art root; sub-directories are searched too
    // Explicit FAData.ini override (--fa2-data).  Empty => the fixed search
    // order in LoadMapScene: gameRoot, exeDir, ..\..\Supplementary, asset root.
    std::string fa2Data;

    bool fullMap = false;               // RenderFullMap (false == Localsize)
    RendererLighting lighting = RendererLighting::Normal;
    bool currentLayers = false;         // RenderCurrentLayers
    bool invisibleInGame = false;       // RenderInvisibleInGame
    bool markStartPositions = false;    // RenderMarkStartings
    bool markOres = false;              // RenderEmphasizeOres
    bool ignoreObjects = true;          // RenderIgnoreObjects
    bool tube = false;                  // Tube

    int progressPort = 0;               // optional PROGRESS sink, unused for now

    // RenderLamps: 0 = no lamp tint (the reference export's state, see
    // the design note), 1 = full lamp tint, 2 = ambient-only at half strength.
    int lamps = 0;
};

// The [Lighting] values a given renderer preset uses (FA2sp
// LightingStruct::GetCurrentLighting: 31001 = Normal, 31002 = Ion storm,
// 31003 = Dominator; Current/None leave `enabled` false).
Lighting PickLighting(const Lighting& source, RendererLighting which);

}   // namespace mrender
