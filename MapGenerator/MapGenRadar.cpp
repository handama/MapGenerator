// ============================================================================
// MapGenRadar.cpp - the radar (mini-map) image.
//
// The reference implementation is FA2sp's own map preview, i.e. the "better map
// preview" branch of SaveMap (FA2sp/Miscs/SaveMap.cpp), not FinalAlert 2's
// legacy minimap this port used to imitate. FA2sp writes that picture into the
// .map as [Preview] / [PreviewPack]; the command-line tool's --radar option asks
// for the same frame as a PNG, and SaveMapFile embeds it into the map.
//
// 1. THE IMAGE
//       width  = MapWidth  * 2
//       height = MapHeight
//    one cell being two pixels wide and one tall. The buffer starts zeroed -
//    BLACK - and cells outside the map stay black.
//
// 2. THE WALK
//    Pixel by pixel, exactly as SaveMap.cpp does it:
//       dx = x;  dy = y * 2 + x % 2;
//       rx = (dx + dy) / 2 + 1;
//       ry = dy - rx + MapWidth + 1;
//    (rx, ry) is the cell that pixel names. Because the walk goes pixel -> cell,
//    the image is already in the orientation the editor shows; the old
//    cell -> pixel walk needed a horizontal fix-up and no longer does.
//
// 3. THE COLOUR
//    a) the tile's radar frame, mixed by the cell's Height over 14:
//           channel = (left * (14 - h) + right * h) / 14
//       FA2's TileData holds the frame's radar bytes in B,G,R order, which is
//       the order this port's TileCellAttr names them after, so the mix is
//       straight through.
//    b) an overlay paints its own "RadarColor=R,G,B" (ore types may take theirs
//       from [Riparius]/[Cruentus]/[Vinifera]/[Aboreus] "MinimapColor=").
//       Rubble overlays are skipped; broken bridges (100/101/231/232) and high
//       bridges (24/25/237/238) keep the ground colour.
//    c) a high bridge paints RGB(107,109,107) over its centre lane and the two
//       perpendicular neighbours, the direction coming from the overlay data
//       (0..8 = NW-SE, 9..17 = NE-SW).
//    d) the default LightingStruct (full ambient, no ground term, 1/128 per
//       height level) scales each channel, truncated and clamped.
//    e) the objects the generator placed, from its own ledgers: the [Terrain]
//       records (vegetation trees and the ore trees TIBTRE01..03) take the
//       [TerrainTypes] colours - TREE green, TIBTRE near black, anything else
//       grey - and every cell of a building's foundation (the neutral tech
//       buildings and the CABHUT repair hut) takes the "object on the cell"
//       grey, or the lighter grey when the type says "NeedsEngineer=yes".
//       Infantry, units and aircraft share that same object grey; vanilla's RMG
//       places none of them, so no cell carries one today.
//    f) every cell within [X-1, X+2] x [Y-1, Y+2] of a waypoint below 8 is
//       painted RGB(240,0,0) - the starting positions.
// ============================================================================

#include "pch.h"
#include "MapGen.h"

#include <algorithm>
#include <cstring>
#include <map>
#include <vector>
#include <objidl.h>      // IStream / PROPID / byte - gdiplus.h needs these first
#include <gdiplus.h>

#pragma comment(lib, "gdiplus.lib")

namespace {

// 0xAARRGGBB, the layout RadarImage::pixels uses.
uint32_t Rgb(unsigned char r, unsigned char g, unsigned char b)
{
    return 0xFF000000u | (static_cast<uint32_t>(r) << 16)
         | (static_cast<uint32_t>(g) << 8) | static_cast<uint32_t>(b);
}

// CLSID of a GDI+ encoder, by MIME type.
bool GetEncoderClsid(const wchar_t* mime, CLSID* clsid)
{
    UINT count = 0;
    UINT bytes = 0;
    if (Gdiplus::GetImageEncodersSize(&count, &bytes) != Gdiplus::Ok || bytes == 0)
        return false;

    std::vector<BYTE> buffer(bytes);
    Gdiplus::ImageCodecInfo* codecs =
        reinterpret_cast<Gdiplus::ImageCodecInfo*>(buffer.data());
    if (Gdiplus::GetImageEncoders(count, bytes, codecs) != Gdiplus::Ok)
        return false;

    for (UINT i = 0; i < count; ++i)
    {
        if (wcscmp(codecs[i].MimeType, mime) == 0)
        {
            *clsid = codecs[i].Clsid;
            return true;
        }
    }
    return false;
}

// Writes the image as a PNG. GDI+ is started and shut down around the call.
bool SaveRadarPng(const RadarImage& image, const wchar_t* path)
{
    if (image.Empty() || path == nullptr)
        return false;

    Gdiplus::GdiplusStartupInput input;
    ULONG_PTR token = 0;
    if (Gdiplus::GdiplusStartup(&token, &input, nullptr) != Gdiplus::Ok)
        return false;

    bool saved = false;
    {
        // The pixels are already 32-bpp BGRA, so the bitmap can wrap them.
        Gdiplus::Bitmap bitmap(
            image.width, image.height, image.width * 4, PixelFormat32bppARGB,
            reinterpret_cast<BYTE*>(const_cast<uint32_t*>(image.pixels.data())));

        CLSID encoder = {};
        if (bitmap.GetLastStatus() == Gdiplus::Ok
            && GetEncoderClsid(L"image/png", &encoder))
        {
            saved = (bitmap.Save(path, &encoder, nullptr) == Gdiplus::Ok);
        }
    }

    Gdiplus::GdiplusShutdown(token);
    return saved;
}

}   // namespace

void RandomMapGenerator::ComputeRadarImage()
{
    radarImage_ = RadarImage();

    if (cellSlots_ == nullptr || size_.mapWidth <= 0 || size_.mapHeight <= 0)
        return;

    // ---- the FA2sp map preview (FA2sp/Miscs/SaveMap.cpp) -------------------
    // The .map's [Map] Size, and TWO pixels per cell along X, one along Y - the
    // frame the game shows as the mission preview.
    const int width = size_.mapWidth;
    const int height = size_.mapHeight;
    const int side = width + height + 1;

    RadarImage image;
    image.width = width * 2;
    image.height = height;
    image.pixels.assign(static_cast<size_t>(image.width) * static_cast<size_t>(image.height),
                        0xFF000000u);          // the buffer starts zeroed: black

    // LightingStruct defaults - what CFinalSunDlgExt::CurrentLighting = 31000
    // produces (LightingStruct::GetCurrentLighting with the shipped values):
    // full ambient, no ground term, and 1/128 of brightness per height level.
    const double ambient = 1.0;
    const double ground = 0.0;
    const double level = 0.0078125;

    // safeColorBtye(): truncate then clamp, exactly like the lambda in SaveMap.
    const auto clampByte = [](int value) -> unsigned char
    {
        if (value > 255) value = 255;
        if (value < 0) value = 0;
        return static_cast<unsigned char>(value);
    };

    // ---- what the generator placed on each cell ---------------------------
    // SaveMap reads this off the live cell's object chain and its TerrainType
    // index; this port keeps ledgers instead:
    //   terrainObjects_  the [Terrain] records - the ore trees (TIBTRE01..03)
    //                    and the vegetation trees (TREE..) the LAT stage plants
    //   structures_      the [Structures] records - the neutral tech buildings
    //                    and the CABHUT bridge-repair hut
    struct ObjectFlags
    {
        unsigned char terrain;       // 0 none, 1 TREE, 2 TIBTRE, 3 other terrain type
        bool building;               // anything on the cell's object chain
        bool needsEngineer;          // a building whose type says "NeedsEngineer=yes"
        bool highBridge;             // the deck of a high bridge and its two lanes

        ObjectFlags() : terrain(0), building(false), needsEngineer(false), highBridge(false) {}
    };
    std::vector<ObjectFlags> objects(static_cast<size_t>(side) * static_cast<size_t>(side));
    const auto flagsAt = [&objects, side](int x, int y) -> ObjectFlags*
    {
        if (x < 0 || y < 0 || x >= side || y >= side)
            return nullptr;
        return &objects[static_cast<size_t>(y) * static_cast<size_t>(side) + static_cast<size_t>(x)];
    };

    // The rules / art INIs, for the questions SaveMap asks about a type.
    char iniPath[MAX_PATH] = "";
    char artPath[MAX_PATH] = "";
    wchar_t wpath[MAX_PATH] = L"";
    if (ResolveGameIni(L"rulesmd.ini", wpath, MAX_PATH))
        WideCharToMultiByte(CP_ACP, 0, wpath, -1, iniPath, MAX_PATH, nullptr, nullptr);
    if (ResolveGameIni(L"artmd.ini", wpath, MAX_PATH))
        WideCharToMultiByte(CP_ACP, 0, wpath, -1, artPath, MAX_PATH, nullptr, nullptr);

    // Terrain objects first: SaveMap's TerrainType colours.
    for (size_t i = 0; i < terrainObjects_.size(); ++i)
    {
        const MapTerrainObject& object = terrainObjects_[i];
        ObjectFlags* flags = flagsAt(object.coords.X, object.coords.Y);
        if (flags == nullptr)
            continue;
        const char* name = object.typeName != nullptr ? object.typeName : "";
        if (std::strstr(name, "TREE") != nullptr)
            flags->terrain = 1;
        else if (std::strstr(name, "TIBTRE") != nullptr)
            flags->terrain = 2;
        else
            flags->terrain = 3;
    }

    // Then the buildings, over their whole foundation. The foundation comes
    // from the art INI's "Foundation=WxH", the same rectangle the placer walked
    // (its cells are base + (col, row), row-major from the position cell).
    for (size_t i = 0; i < structures_.size(); ++i)
    {
        const MapStructure& structure = structures_[i];
        const char* name = structure.typeName != nullptr ? structure.typeName : "";
        if (name[0] == '\0')
            continue;

        int foundationW = 1;
        int foundationH = 1;
        if (artPath[0] != '\0')
        {
            char text[32] = "";
            RmReadString(name, "Foundation", "", text, sizeof(text), artPath);
            int w = 0;
            int h = 0;
            if (std::sscanf(text, "%dx%d", &w, &h) == 2 && w > 0 && h > 0)
            {
                foundationW = w;
                foundationH = h;
            }
        }

        bool needsEngineer = false;
        if (iniPath[0] != '\0')
        {
            char text[32] = "";
            RmReadString(name, "NeedsEngineer", "", text, sizeof(text), iniPath);
            needsEngineer = text[0] == '1' || text[0] == 'T' || text[0] == 't'
                         || text[0] == 'Y' || text[0] == 'y';
        }

        for (int row = 0; row < foundationH; ++row)
        {
            for (int col = 0; col < foundationW; ++col)
            {
                ObjectFlags* flags = flagsAt(structure.coords.X + col, structure.coords.Y + row);
                if (flags == nullptr)
                    continue;
                flags->building = true;
                if (needsEngineer)
                    flags->needsEngineer = true;
            }
        }
    }

    // High bridges. SaveMap paints RGB(107,109,107) over the centre lane of a
    // high bridge *and* its two perpendicular neighbours; the overlay data says
    // which way the span runs - 0..8 is NW-SE (the neighbours are above and
    // below), 9..17 is NE-SW (left and right). The bridge's own overlay colour
    // is deliberately not used, so without this pass the deck would keep the
    // water underneath it.
    for (int cy = 0; cy < side; ++cy)
    {
        for (int cx = 0; cx < side; ++cx)
        {
            MapCell* cell = CellAt(cx, cy);
            if (cell == nullptr || cell == &invalidCell_)
                continue;
            const int overlay = cell->OverlayTypeIndex;
            if (overlay != 24 && overlay != 25 && overlay != 237 && overlay != 238)
                continue;

            const int data = cell->OverlayData;
            int stepX = 0;
            int stepY = 0;
            if (data >= 0 && data <= 8)         // NW-SE
                stepY = 1;
            else if (data >= 9 && data <= 17)   // NE-SW
                stepX = 1;
            else
                continue;

            for (int lane = -1; lane <= 1; ++lane)
            {
                ObjectFlags* flags = flagsAt(cx + stepX * lane, cy + stepY * lane);
                if (flags != nullptr)
                    flags->highBridge = true;
            }
        }
    }

    // Every pixel names a cell: the same walk SaveMap.cpp does, so the two
    // implementations stay comparable line for line.
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width * 2; ++x)
        {
            const int dx = x;
            const int dy = y * 2 + x % 2;
            const int rx = (dx + dy) / 2 + 1;
            const int ry = dy - rx + width + 1;

            MapCell* cell = CellAt(rx, ry);
            if (cell == nullptr || cell == &invalidCell_)
                continue;                        // outside the map: stays black

            // ---- the tile's radar colour -------------------------------
            int tile = cell->IsoTileTypeIndex;
            if (tile < 0 || static_cast<size_t>(tile) >= tileCellAttrs_.size())
                tile = 0;
            const TileCellAttr* attr = TileCellAttrAt(tile, cell->Height);
            if (attr == nullptr)                 // no frame: leave the cell black
                continue;

            int h = cell->Height;
            if (h < 0) h = 0;
            if (h > 14) h = 14;
            int r = (attr->radarRedLeft   * (14 - h) + attr->radarRedRight   * h) / 14;
            int g = (attr->radarGreenLeft * (14 - h) + attr->radarGreenRight * h) / 14;
            int b = (attr->radarBlueLeft  * (14 - h) + attr->radarBlueRight  * h) / 14;

            // ---- overlay -------------------------------------------------
            const int overlay = cell->OverlayTypeIndex;
            if (overlay >= 0 && static_cast<size_t>(overlay) < overlayTypes_.size())
            {
                const OverlayTypeInfo& info = overlayTypes_[static_cast<size_t>(overlay)];
                // Rubble is skipped by the preview. Broken bridges (100/101/
                // 231/232) and high bridges (24/25/237/238) keep the ground
                // colour; everything else paints the overlay's radar colour.
                const bool brokenBridge = overlay == 100 || overlay == 101
                                       || overlay == 231 || overlay == 232;
                const bool highBridge = overlay == 24 || overlay == 25
                                     || overlay == 237 || overlay == 238;
                if (!info.isRubble && !brokenBridge && !highBridge)
                {
                    r = info.radarR;
                    g = info.radarG;
                    b = info.radarB;
                }
            }

            const ObjectFlags* flags = flagsAt(rx, ry);

            // ---- high bridge -------------------------------------------
            // SaveMap's "if (cellExt.AroundHighBridge)" line, i.e. after the
            // overlay and before the terrain/object colours.
            if (flags != nullptr && flags->highBridge)
            {
                r = 107; g = 109; b = 107;
            }

            // ---- terrain objects and buildings ---------------------------
            if (flags != nullptr)
            {
                // [TerrainTypes]: TREE is green, TIBTRE nearly black, anything
                // else a neutral grey - and this happens *before* the object
                // greys, so a building wins over a tree on the same cell.
                if (flags->terrain == 1)
                {
                    r = 0; g = 194; b = 0;
                }
                else if (flags->terrain == 2)
                {
                    r = 10; g = 10; b = 10;
                }
                else if (flags->terrain == 3)
                {
                    r = 69; g = 68; b = 69;
                }
                // "no need to get house color" - anything on the cell is grey,
                // and a building that needs an engineer is a lighter grey.
                if (flags->building)
                {
                    r = 123; g = 125; b = 123;
                }
                if (flags->needsEngineer)
                {
                    r = 215; g = 215; b = 215;
                }
            }

            // ---- lighting ------------------------------------------------
            const double light = ambient - ground + level * h;
            const unsigned char outR = clampByte(static_cast<int>(r * light));
            const unsigned char outG = clampByte(static_cast<int>(g * light));
            const unsigned char outB = clampByte(static_cast<int>(b * light));

            // ---- starting positions --------------------------------------
            // Red over every cell within [X-1, X+2] x [Y-1, Y+2] of a waypoint
            // below 8 - SaveMap's loop, verbatim.
            uint32_t colour = Rgb(outR, outG, outB);
            for (size_t i = 0; i < startingPoints_.size(); ++i)
            {
                const StartingPointRecord& sp = startingPoints_[i];
                if (sp.index < 0 || sp.index >= 8)
                    continue;
                if (rx - sp.coords.X <= 2 && rx - sp.coords.X >= -1
                    && ry - sp.coords.Y <= 2 && ry - sp.coords.Y >= -1)
                {
                    colour = Rgb(240, 0, 0);
                    break;
                }
            }

            const size_t row = static_cast<size_t>(y) * static_cast<size_t>(image.width);
            image.pixels[row + static_cast<size_t>(x)] = colour;
        }
    }

    radarImage_ = image;

    // The frame stays in memory. Writing it out is the caller's decision: the
    // command-line tool's --radar option asks for a picture, SaveMapFile embeds
    // the very same frame into the map as [Preview] / [PreviewPack].
}

// Same frame, written as a PNG. GDI+ is started and shut down inside the call.
bool RandomMapGenerator::SaveRadarPreview(const wchar_t* path) const
{
    if (path == nullptr || radarImage_.Empty())
        return false;
    return SaveRadarPng(radarImage_, path);
}
