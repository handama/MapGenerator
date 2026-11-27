#pragma once
// ============================================================================
// Fa2\Fa2Shim.h - the host-call shims for the verbatim FA2sp draw-layer port.
//
// The port copies FA2sp\Ext\CIsoView\Body.DrawObjects.cpp function by function,
// changing ONLY the host calls: every FA2sp symbol below forwards to the
// software renderer that already exists in MapRenderBlit.cpp /
// MapRenderPalette.cpp. No algorithm, branch or offset is altered here.
//
//   CIsoViewExt::BlitSHPTransparent          -> mrender::BlitSHPTransparent
//   CIsoViewExt::BlitSHPTransparent_Building -> mrender::BlitSHPTransparent_Building
//   CIsoViewExt::MaskShadowPixels            -> mrender::MaskShadowPixels
//   CIsoViewExt::DrawShadowMask              -> mrender::DrawShadowMask
//   CIsoViewExt::window / boundary / ddsd    -> the BlitContext that owns them
//
// DirectDraw and MFC are not available headless, so:
//   DDSURFACEDESC2 + lpSurface  -> the BlitContext reference (carries
//                                  Framebuffer + WindowRect + DdbBoundary)
//   DDBoundary                  -> mrender::DdbBoundary (same fields)
//   ImageDataClass*             -> const IndexedImage* (already decoded)
// ============================================================================

#include "../MapRenderBlit.h"
#include "../MapRenderPalette.h"

namespace Fa2
{
// The draw state FA2sp keeps in process-wide statics
// (CIsoViewExt::window, ddsd, boundary, LightingStruct::CurrentLighting, ...)
// lives in exactly one BlitContext, owned by the draw layer.
using DrawContext = mrender::BlitContext;

// ---------------------------------------------------------------------------
// Body.Blit.cpp:BlitSHPTransparent
//   (DDSURFACEDESC2& ddsd, DDBoundary& boundary, RECT& window, int x, int y,
//    ImageDataClass* pd, Palette* newPal, COLORREF remapColor, BYTE alpha,
//    int extraLightType, bool remap, int8_t* objectOverlapMask)
// Signature is preserved; the surface arguments collapse into `ctx`, which
// carries the framebuffer, boundary and window it would have been given.
// ---------------------------------------------------------------------------
inline void BlitSHPTransparent(DrawContext& ctx, int x, int y, const mrender::IndexedImage& pd,
                               const mrender::Palette* newPal, mrender::Bgr remapColor,
                               unsigned char alpha, int extraLightType, bool remap,
                               std::vector<int8_t>* objectOverlapMask)
{
    mrender::BlitSHPTransparent(ctx, x, y, pd, newPal, alpha, remapColor, extraLightType, remap,
                                objectOverlapMask);
}

// Body.Blit.cpp:BlitSHPTransparent_Building (the per-strip building blitter).
inline void BlitSHPTransparent_Building(DrawContext& ctx, int x, int y,
                                        const mrender::IndexedImage& pd,
                                        const mrender::Palette* newPal, unsigned char alpha)
{
    mrender::BlitSHPTransparent_Building(ctx, x, y, pd, newPal, alpha);
}

// Body.Blit.cpp:BlitSHPTransparent_AlphaImage (drawTerrainAnim's alpha frames).
inline void BlitSHPTransparent_AlphaImage(DrawContext& ctx, int x, int y,
                                          const mrender::IndexedImage& pd)
{
    mrender::BlitSHPTransparent_AlphaImage(ctx, x, y, pd);
}

// Body.Blit.cpp:MaskShadowPixels - composes one object's shadow into a mask.
// FA2sp passes (window, x, y, pd, shadowMask, shadowHeightMask, height).
inline void MaskShadowPixels(const DrawContext& ctx, int x, int y,
                             const mrender::IndexedImage& pd, std::vector<uint8_t>& shadowMask,
                             std::vector<uint8_t>& shadowHeightMask, unsigned char height)
{
    mrender::MaskShadowPixels(ctx.window, x, y, pd, shadowMask, shadowHeightMask, height,
                              ctx.preciseDepth);
}

// Body.Blit.cpp:DrawShadowMask - applies the three composed masks to the
// framebuffer (the loop-3/loop-4 boundary call).
inline void DrawShadowMask(DrawContext& ctx, const std::vector<uint8_t>& shadowMask,
                           const std::vector<uint8_t>& shadowHeightMask,
                           const std::vector<int>& cellHeightMask)
{
    mrender::DrawShadowMask(ctx.fb, ctx.boundary, ctx.window, shadowMask, shadowHeightMask,
                            cellHeightMask, ctx.preciseDepth);
}

// CIsoViewExt::CurrentDrawCellLocation - the palette key of the cell being
// drawn; the draw layer sets it before every object.
inline void SetCurrentDrawCell(DrawContext& ctx, short x, short y, short height)
{
    ctx.currentCell.x = x;
    ctx.currentCell.y = y;
    ctx.currentCell.height = height;
}

// ExtConfigs::DirectXRendering is false in this build; the port keeps the
// branch structure and every DirectX call is compiled out at the call site.
constexpr bool DirectXRendering = false;

}   // namespace Fa2
