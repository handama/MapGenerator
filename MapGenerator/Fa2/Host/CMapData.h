#pragma once
// ============================================================================
// Fa2\Host\CMapData.h - host-container replacement for the FinalAlert SDK
// header <CMapData.h>.
//
// This is the ONLY kind of file in the Fa2 port whose body is written by us:
// the SDK header is an editor container, not renderer logic.  Every symbol the
// copied FA2sp headers and sources reference is provided here with the same
// name, the same member names and the same meaning; CString/CRect/CPoint are
// replaced by std::string/the local geometry structs, nothing else changes.
//
// CellData / CMapDataExt are the two that carry real renderer state, so their
// data members are declared here and filled by Fa2\CMapDataExt.cpp from the
// mrender scene (CMapDataExt::AttachScene).
// ============================================================================

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

// ---------------------------------------------------------------------------
// The SDK's basic value types (MapCoord.h / RGBClass.h in the FinalAlert tree).
// ---------------------------------------------------------------------------
struct MapCoord
{
    short X = 0;
    short Y = 0;

    MapCoord() = default;
    MapCoord(short x, short y) : X(x), Y(y) {}

    bool operator==(const MapCoord& other) const { return X == other.X && Y == other.Y; }
    bool operator!=(const MapCoord& other) const { return !(*this == other); }
    bool operator<(const MapCoord& other) const
    {
        return X != other.X ? X < other.X : Y < other.Y;
    }
};

class RGBClass
{
public:
    unsigned char R = 0;
    unsigned char G = 0;
    unsigned char B = 0;

    RGBClass() = default;
    RGBClass(unsigned char r, unsigned char g, unsigned char b) : R(r), G(g), B(b) {}

    bool operator==(const RGBClass& other) const { return R == other.R && G == other.G && B == other.B; }
    bool operator!=(const RGBClass& other) const { return !(*this == other); }
    bool operator<(const RGBClass& other) const
    {
        if (R != other.R)
            return R < other.R;
        if (G != other.G)
            return G < other.G;
        return B < other.B;
    }
};

// HSVClass and the RGB<->HSV conversions FA2sp relies on (Palettes.cpp
// RemapColors builds the 16 remap shades through HSVClass).  Same integer
// arithmetic as the SDK: hue in [0,255], saturation/value in [0,255].
class HSVClass
{
public:
    unsigned char H = 0;
    unsigned char S = 0;
    unsigned char V = 0;

    HSVClass() = default;
    HSVClass(unsigned char h, unsigned char s, unsigned char v) : H(h), S(s), V(v) {}

    operator RGBClass() const;
    HSVClass& operator=(const RGBClass& rgb);
};

// ---------------------------------------------------------------------------
// 3D terrain vertices (CMapData\Body.h: VertexHeight / VertexType).
// ---------------------------------------------------------------------------
enum class VertexType : int
{
    Ground = 0,
    Ramp = 1,
    Level = 2,
    Cliff = 3,
    Water = 4,
};

struct VertexHeight
{
    MapCoord Coord;
    short Height = 0;
    VertexType Type = VertexType::Ground;

    bool operator==(const VertexHeight& other) const
    {
        return Coord == other.Coord && Height == other.Height && Type == other.Type;
    }
    bool operator<(const VertexHeight& other) const
    {
        if (!(Coord == other.Coord))
            return Coord < other.Coord;
        if (Height != other.Height)
            return Height < other.Height;
        return static_cast<int>(Type) < static_cast<int>(other.Type);
    }
};

// ---------------------------------------------------------------------------
// CellData - the SDK's per-cell record.  Only the members the renderer reads
// are present, with the SDK names (CellData.h in the FinalAlert tree):
//   TileIndex / TileSubIndex / Height / Level / Overlay / OverlayData /
//   Structure / Unit / Infantry / Smudge / Flag.AltIndex / IsWaypoint .
// ---------------------------------------------------------------------------
struct CellData
{
    short TileIndex = -1;
    unsigned char TileSubIndex = 0;
    unsigned char Height = 0;      // terrain level 0..15
    unsigned char Level = 0;       // virtual height (bridge/ramp)
    unsigned char Overlay = 0xFF;  // 0xFF == none
    unsigned char OverlayData = 0;
    short Structure = -1;
    short Unit = -1;
    short Infantry = -1;
    short Smudge = -1;
    unsigned char SmudgeData = 0;
    unsigned char Island = 0;
    struct Flags
    {
        unsigned char AltIndex = 0;
        bool IsWaypoint : 1;
        bool IsCellTag : 1;
        bool Redraw : 1;
    } Flag{};
    // Land type as the engine stores it (0 clear, 1 road, 2 water, 3 rock, ...)
    unsigned char LandType = 0;
};

// ---------------------------------------------------------------------------
// CMapData - the map document container.  In FA2sp this is a singleton that
// owns CellData for the whole map plus the ini size; the port fills it from the
// loaded scene (Fa2\CMapDataExt.cpp).
// ---------------------------------------------------------------------------
class CMapData
{
public:
    static CMapData* Instance;

    int MapWidth = 0;      // cells in X ([Map] Size width)
    int MapHeight = 0;     // cells in Y
    int MapLocalSizeX = 0; // [Map] LocalSize
    int MapLocalSizeY = 0;

    std::vector<CellData> Cells;   // row-major, MapWidth * MapHeight

    bool IsCoordInMap(int x, int y) const
    {
        return x >= 0 && y >= 0 && x < MapWidth && y < MapHeight;
    }

    // CellDataExt.cpp equivalent: the SDK's inline index helper.
    int GetCoordIndex(int x, int y) const { return y * MapWidth + x; }

    CellData* TryGetCellAt(int x, int y)
    {
        if (!IsCoordInMap(x, y))
            return nullptr;
        return &Cells[static_cast<size_t>(GetCoordIndex(x, y))];
    }
};
