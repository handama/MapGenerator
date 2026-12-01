#pragma once
// ============================================================================
// MapRenderBlit.h - the software blitters, ported from
// FA2sp\Ext\CIsoView\Body.Blit.cpp (the ddraw rendering path).
//
// The destination is a 32bpp B,G,R,X framebuffer that the renderer owns; the
// "X" byte is kept at 0 exactly like the DirectDraw surface FA2sp locks.
// FA2sp keeps its draw state in process-wide statics (CIsoViewExt::window,
// ExtConfigs::PreciseDepthCalculation, LightingStruct::CurrentLighting, ...);
// here that state is collected in BlitContext so the same code can run
// headless. Every offset, clip rule and blend-table lookup is copied verbatim -
// see the comments at each site for the quirks that must not be "fixed".
// ============================================================================

#include "MapRenderModel.h"
#include "MapRenderPalette.h"

#include <cstdint>
#include <vector>

namespace mrender
{
class PaletteManager;

// The locked DirectDraw surface: ddsd.dwWidth/dwHeight/lPitch + lpSurface.
struct Framebuffer
{
    uint8_t* pixels = nullptr;
    int width = 0;
    int height = 0;
    int pitch = 0;      // bytes per row (width * 4 for the surfaces we create)
};

// FA2sp's DDBoundary.
struct DdbBoundary
{
    int width = 0;
    int height = 0;
    int pitch = 0;
};

// A RECT used for the blit window.
struct WindowRect
{
    int left = 0;
    int top = 0;
    int right = 0;
    int bottom = 0;

    int Width() const { return right - left; }
    int Height() const { return bottom - top; }
};

// CellLocation (CIsoViewExt::CurrentDrawCellLocation) comes from
// MapRenderPalette.h - the palettes are keyed by it.

// The three palette arguments the blitters need. Palettes are owned by the
// PaletteManager and stay valid for the whole render.
struct BlitPaletteArg
{
    const Palette* palette = nullptr;
    Bgr remapColor;      // BGRStruct house colour
};

// Everything the blit functions read from FA2sp's global state.
struct BlitContext
{
    Framebuffer fb;
    WindowRect window;
    DdbBoundary boundary;
    PaletteManager* palettes = nullptr;

    CellLocation currentCell;

    // ExtConfigs::PreciseDepthCalculation (the acceptance map runs with yes).
    bool preciseDepth = true;
    // LightingStruct::CurrentLighting != LightingStruct::NoLighting.
    bool lighting = false;
    // Renderer state: always "map render" for this tool, current layers off.
    bool renderingMap = true;
    bool renderCurrentLayers = false;
    Rgb oreColor, playerColor;
    uint8_t oreOpacity = 255;       // base-pixel weight, 255 disables the tint
    uint8_t playerOpacity = 255;

    // Diagnostics: images / tile blocks the draw side had to skip.
    int64_t skippedImages = 0;
};

// alphaBlendTable[a][b] = (a * b) >> 8 - division by 256, not 255.
extern uint8_t alphaBlendTable[256][256];
void InitAlphaTable();

// The 60x30 diamond mask (first = 2*|r-14|, last = 59-first).
extern bool TilePixels[1800];

// ---------------------------------------------------------------------------
// Blitters
// ---------------------------------------------------------------------------
// Body.Blit.cpp:BlitTerrain. The caller has already subtracted (60,30) from the
// cell's screen position, the function adds (+61,+1) itself.
void BlitTerrain(BlitContext& ctx, int x, int y, const TileBlock& subTile, const Palette* pal,
                 uint8_t alpha, std::vector<uint8_t>* mask, std::vector<uint8_t>* heightMask,
                 uint8_t height, std::vector<int>* cellHeightMask, int tileSet,
                 std::vector<int8_t>* objectOverlapMask);

// Body.Blit.cpp:BlitSHPTransparent - units, infantry, aircraft, terrain,
// smudges, overlays, animations. Adds (+31,-29) itself. `houseColor` is the
// BGRStruct of the object's house and only matters for remapable images.
void BlitSHPTransparent(BlitContext& ctx, int x, int y, const IndexedImage& pd, const Palette* newPal,
                        uint8_t alpha, Bgr houseColor, int extraLightType, bool remap,
                        std::vector<int8_t>* objectOverlapMask);

// Body.Blit.cpp:BlitSHPTransparent_Building - the diamond strips of one
// building part. Adds (+31,-29) itself.
void BlitSHPTransparent_Building(BlitContext& ctx, int x, int y, const IndexedImage& pd,
                                 const Palette* newPal, uint8_t alpha);

// Body.Blit.cpp:BlitSHPTransparent_AlphaImage. Index 127 is a gap, and the
// framebuffer is only ever brightened: dst = min((dst*factor)>>8, 255).
void BlitSHPTransparent_AlphaImage(BlitContext& ctx, int x, int y, const IndexedImage& pd);

// Body.Blit.cpp:MaskShadowPixels - records which pixels a shadow SHP covers.
void MaskShadowPixels(const WindowRect& window, int x, int y, const IndexedImage& pd,
                      std::vector<uint8_t>& mask, std::vector<uint8_t>& heightMask, uint8_t height,
                      bool preciseDepth);

// Body.Blit.cpp:DrawShadowMask - darkens the composed shadow mask.
void DrawShadowMask(Framebuffer& fb, const DdbBoundary& boundary, const WindowRect& window,
                    const std::vector<uint8_t>& mask, const std::vector<uint8_t>& shadowHeightMask,
                    const std::vector<int>& cellHeightMask, bool preciseDepth);

// helpers shared with the draw side
ValidRange RowRange(const IndexedImage& image, int row);
ValidRange RowRange(const TileBlock& block, int row);

}   // namespace mrender
