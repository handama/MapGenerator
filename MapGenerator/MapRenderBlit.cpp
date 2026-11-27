#include "pch.h"
#undef min
#undef max
// ============================================================================
// MapRenderBlit.cpp - software blitters.
//
// Port of FA2sp\Ext\CIsoView\Body.Blit.cpp, the DirectDraw (software) path.
// Everything that affects pixels is reproduced literally; the places where the
// original looks redundant are marked "FA2sp quirk" and must not be cleaned up.
// The DirectX (GPU) halves of the original file are not ported - the renderer
// only implements the ddraw path, which is what the acceptance PNG came from.
// ============================================================================

#include "MapRenderBlit.h"

#include "MapRenderPalette.h"

#include <algorithm>
#include <cstring>

namespace mrender
{
uint8_t alphaBlendTable[256][256];
bool TilePixels[1800];

void InitAlphaTable()
{
    static bool initialized = false;
    if (initialized)
        return;
    for (int i = 0; i < 256; ++i)
        for (int j = 0; j < 256; ++j)
            alphaBlendTable[i][j] = static_cast<uint8_t>((i * j) >> 8);
    // The 60x30 diamond: row r is valid from first = 2*|r-14| to
    // last = 59 - first. This reproduces the literal CIsoViewExt::TilePixels
    // table element for element (checked row by row against Body.Blit.cpp).
    for (int r = 0; r < 30; ++r)
    {
        const int first = 2 * (r > 14 ? r - 14 : 14 - r);
        const int last = 59 - first;
        for (int c = 0; c < 60; ++c)
            TilePixels[r * 60 + c] = (c >= first && c <= last);
    }
    initialized = true;
}

// An empty row is {FullWidth - 1, 0}; callers of the original dereference
// pPixelValidRanges unconditionally, this loader-free port tolerates a missing
// table by treating the row as "everything valid".
ValidRange RowRange(const IndexedImage& image, int row)
{
    if (row >= 0 && row < static_cast<int>(image.ranges.size()))
        return image.ranges[static_cast<size_t>(row)];
    ValidRange full;
    full.First = 0;
    full.Last = static_cast<int16_t>(image.fullWidth - 1);
    return full;
}

ValidRange RowRange(const TileBlock& block, int row)
{
    if (block.ranges && row >= 0 && row < static_cast<int>(block.ranges->size()))
        return (*block.ranges)[static_cast<size_t>(row)];
    ValidRange full;
    full.First = 0;
    full.Last = static_cast<int16_t>(block.blockWidth - 1);
    return full;
}

namespace
{
// ---------------------------------------------------------------------------
// BlitTerrainImpl - port of the template in Body.Blit.cpp. The original
// instantiates 256 variants through a dispatch table for speed; the flag
// combination is identical, so this port evaluates the same flags at run time.
// ---------------------------------------------------------------------------
void BlitTerrainImpl(BlitContext& ctx, int x, int y, const TileBlock& subTile, const Palette* pal,
                     uint8_t alpha, std::vector<uint8_t>* mask, std::vector<uint8_t>* heightMask,
                     uint8_t height, std::vector<int8_t>* objectOverlapMask,
                     bool flatToGround, bool maskShadow, bool alphaBlend, bool multiSel, bool ore,
                     bool player, bool objectOverlap, const Rgb* selColor, uint8_t playerOpacity,
                     const Rgb* playerColor, const Rgb& oreColor, uint8_t oreOpacity)
{
    constexpr int TILE_WIDTH = 60;
    constexpr int TILE_HEIGHT = 30;
    constexpr int BPP = 4;
    const Bgr SHADOW_COLOR;

    const int swidth = subTile.blockWidth;
    const int sheight = subTile.blockHeight;

    Framebuffer& fb = ctx.fb;
    const WindowRect& window = ctx.window;

    WindowRect srcRect;
    srcRect.right = swidth;
    srcRect.bottom = sheight;
    WindowRect destRect;
    destRect.left = x;
    destRect.top = y;
    destRect.right = x + swidth;
    destRect.bottom = y + sheight;

    // FA2sp quirk: the left/top clip uses 1 - destRect.left, which is one more
    // than the clipped amount. Reproduced as written.
    if (destRect.left < 0) srcRect.left = 1 - destRect.left;
    if (destRect.top < 0) srcRect.top = 1 - destRect.top;
    if (x + swidth > window.right)
    {
        srcRect.right = swidth - ((x + swidth) - window.right);
        destRect.right = window.right;
    }
    if (y + sheight > window.bottom)
    {
        srcRect.bottom = sheight - ((y + sheight) - window.bottom);
        destRect.bottom = window.bottom;
    }

    if (srcRect.right <= srcRect.left || srcRect.bottom <= srcRect.top)
        return;

    const uint8_t* srcBase = subTile.image ? subTile.image->data() : nullptr;
    if (srcBase == nullptr)
        return;
    uint8_t* dst = fb.pixels;
    uint8_t* destBase = dst + destRect.top * fb.pitch + destRect.left * BPP;
    uint8_t* surfaceEnd = dst + fb.pitch * fb.height;

    for (int row = srcRect.top; row < srcRect.bottom; ++row)
    {
        const ValidRange range = RowRange(subTile, row);
        int left = std::max(static_cast<int>(range.First), srcRect.left);
        int right = std::min(static_cast<int>(range.Last), srcRect.right - 1);
        if (left > right)
            continue;

        const uint8_t* srcPtr = srcBase + row * swidth + left;
        uint8_t* destPtr = destBase + row * fb.pitch + left * BPP;

        for (int col = left; col <= right; ++col, ++srcPtr, destPtr += BPP)
        {
            if (flatToGround)
            {
                const int cx = col + subTile.xMinusExX;
                const int cy = row + subTile.yMinusExY;
                const int posInTile = cx + cy * TILE_WIDTH;
                if (cx < 0 || cx >= TILE_WIDTH || cy < 0 || cy >= TILE_HEIGHT || !TilePixels[posInTile])
                    continue;
            }

            const uint8_t pixelValue = *srcPtr;
            if (pixelValue == 0)
                continue;

            // FA2sp quirk: only the inner loop is left, the row tail is lost.
            if (destPtr + BPP > surfaceEnd)
                break;

            Bgr c = pal->Data[pixelValue];

            if (maskShadow)
            {
                const int wx = destRect.left + col;
                const int wy = destRect.top + row;
                if (wx >= window.left && wx < window.right && wy >= window.top && wy < window.bottom)
                {
                    const int index = wx - window.left + (wy - window.top) * (window.right - window.left);
                    if (static_cast<int>((*heightMask)[index]) >= static_cast<int>(height))
                    {
                        if (uint8_t shadow = (*mask)[index])
                        {
                            const uint8_t keep = alphaBlendTable[255][127];
                            const uint8_t blend = static_cast<uint8_t>(255 - keep);
                            c.R = static_cast<uint8_t>(alphaBlendTable[SHADOW_COLOR.R][blend] + alphaBlendTable[c.R][keep]);
                            c.G = static_cast<uint8_t>(alphaBlendTable[SHADOW_COLOR.G][blend] + alphaBlendTable[c.G][keep]);
                            c.B = static_cast<uint8_t>(alphaBlendTable[SHADOW_COLOR.B][blend] + alphaBlendTable[c.B][keep]);
                        }
                    }
                }
            }

            if (objectOverlap)
            {
                const int wx = destRect.left + col;
                const int wy = destRect.top + row;
                if (wx >= window.left && wx < window.right && wy >= window.top && wy < window.bottom)
                {
                    const int index = wx - window.left + (wy - window.top) * (window.right - window.left);
                    if (static_cast<int>((*objectOverlapMask)[index]) + 2 >= static_cast<int>(height))
                        continue;
                }
            }

            if (alphaBlend)
            {
                const Bgr ori = *reinterpret_cast<const Bgr*>(destPtr);
                c.B = static_cast<uint8_t>(alphaBlendTable[c.B][alpha] + alphaBlendTable[ori.B][255 - alpha]);
                c.G = static_cast<uint8_t>(alphaBlendTable[c.G][alpha] + alphaBlendTable[ori.G][255 - alpha]);
                c.R = static_cast<uint8_t>(alphaBlendTable[c.R][alpha] + alphaBlendTable[ori.R][255 - alpha]);
            }

            if (multiSel && selColor != nullptr)
            {
                const uint8_t selAlpha = static_cast<uint8_t>(255.0f * 0.5f);
                c.B = static_cast<uint8_t>(alphaBlendTable[c.B][255 - selAlpha] + alphaBlendTable[selColor->B][selAlpha]);
                c.G = static_cast<uint8_t>(alphaBlendTable[c.G][255 - selAlpha] + alphaBlendTable[selColor->G][selAlpha]);
                c.R = static_cast<uint8_t>(alphaBlendTable[c.R][255 - selAlpha] + alphaBlendTable[selColor->R][selAlpha]);
            }

            if (ore)
            {
                c.B = static_cast<uint8_t>(alphaBlendTable[c.B][oreOpacity] + alphaBlendTable[oreColor.B][255 - oreOpacity]);
                c.G = static_cast<uint8_t>(alphaBlendTable[c.G][oreOpacity] + alphaBlendTable[oreColor.G][255 - oreOpacity]);
                c.R = static_cast<uint8_t>(alphaBlendTable[c.R][oreOpacity] + alphaBlendTable[oreColor.R][255 - oreOpacity]);
            }

            if (player && playerOpacity > 0 && playerColor != nullptr)
            {
                c.B = static_cast<uint8_t>(alphaBlendTable[c.B][playerOpacity] + alphaBlendTable[playerColor->B][255 - playerOpacity]);
                c.G = static_cast<uint8_t>(alphaBlendTable[c.G][playerOpacity] + alphaBlendTable[playerColor->G][255 - playerOpacity]);
                c.R = static_cast<uint8_t>(alphaBlendTable[c.R][playerOpacity] + alphaBlendTable[playerColor->R][255 - playerOpacity]);
            }

            std::memcpy(destPtr, &c, BPP);
        }
    }
}
}   // namespace

void BlitTerrain(BlitContext& ctx, int x, int y, const TileBlock& subTile, const Palette* pal,
                 uint8_t alpha, std::vector<uint8_t>* mask, std::vector<uint8_t>* heightMask,
                 uint8_t height, std::vector<int>* cellHeightMask, int tileSet,
                 std::vector<int8_t>* objectOverlapMask)
{
    (void)tileSet;
    if (alpha == 0 || !subTile.hasValidImage || !subTile.image || ctx.fb.pixels == nullptr)
        return;

    if (!ctx.preciseDepth)
    {
        mask = nullptr;
        heightMask = nullptr;
        cellHeightMask = nullptr;
        objectOverlapMask = nullptr;
    }

    constexpr int X_OFFSET = 61;
    constexpr int Y_OFFSET = 1;
    x += X_OFFSET;
    y += Y_OFFSET;

    // CMapDataExt::BuildBaseHeightMask + BlitCellHeightMask: the per-pixel
    // ground height used by DrawShadowMask's precise-depth cull. The base is
    // derived geometrically from the block, not from the TMP Z plane.
    if (cellHeightMask != nullptr && !cellHeightMask->empty())
    {
        const int swidth = subTile.blockWidth;
        const int sheight = subTile.blockHeight;
        const int winLeft = ctx.window.left;
        const int winTop = ctx.window.top;
        const int maskWidth = ctx.window.right - winLeft;
        const int maskHeight = ctx.window.bottom - winTop;
        const bool extraDepth = subTile.yMinusExY < 0;
        // TileBlockExt::ExtraSize.y is not carried by the model; a block is a
        // 60x30 canvas plus extra rows, so this is the exact remainder.
        const int extraSizeY = std::max(0, sheight - 30);
        const bool extraDepth2 = subTile.yMinusExY + extraSizeY <= 15;
        const int add = static_cast<int>(height) * 30;
        for (int row = 0; row < sheight; ++row)
        {
            const int wy = y + row - winTop;
            if (wy < 0 || wy >= maskHeight)
                continue;
            int left = 0;
            int right = swidth - 1;
            if (subTile.ranges && static_cast<size_t>(row) < subTile.ranges->size())
            {
                left = (*subTile.ranges)[static_cast<size_t>(row)].First;
                right = (*subTile.ranges)[static_cast<size_t>(row)].Last;
            }
            if (left < 0) left = 0;
            if (right >= swidth) right = swidth - 1;
            if (left > right)
                continue;
            int startX = x + left - winLeft;
            int shift = 0;
            if (startX < 0)
            {
                shift = -startX;
                startX = 0;
            }
            int count = right - left + 1 - shift;
            if (count <= 0)
                continue;
            if (startX + count > maskWidth)
                count = maskWidth - startX;
            if (count <= 0)
                continue;
            int* dstPtr = cellHeightMask->data() + wy * maskWidth + startX;
            for (int i = 0; i < count; ++i)
            {
                const int col = left + shift + i;
                const int cellRowIdx = col + subTile.xMinusExX;
                int yOffset = 0;
                if (cellRowIdx >= 0 && cellRowIdx <= 30)
                    yOffset = (cellRowIdx + 2) / 2;
                else if (cellRowIdx > 30 && cellRowIdx <= 60)
                    yOffset = (60 - cellRowIdx + 1) / 2;
                yOffset = std::min(15, yOffset);
                const int offset = (-subTile.yMinusExY - 15 - row);
                int base = -yOffset + (extraDepth ? (offset + 30) : 0) + (extraDepth2 ? 30 : 0) - 2;
                base = std::clamp(base, 0, 255);
                const int value = base + add;
                dstPtr[i] = value > 0 ? value : 0;
            }
        }
    }

    const Palette* newPal = pal;
    Bgr dummyColor;
    if (ctx.lighting && ctx.palettes != nullptr)
        newPal = ctx.palettes->GetObjectPalette(pal, dummyColor, false, ctx.currentCell);
    if (newPal == nullptr)
        return;

    // Editor-only overlays (multi selection, ore / start position emphasis) are
    // all disabled for the map renderer, exactly like RenderingMap without
    // RenderCurrentLayers.
    const bool multiSelected = false;
    const bool isEmphasizingOre = false;
    const bool isEmphasizingPlayer = false;
    const Rgb oreColor;
    const uint8_t oreOpacity = 0;
    const Rgb* selColor = nullptr;
    const Rgb* playerColor = nullptr;
    const uint8_t playerOpacity = 0;

    const bool flatToGround = false;   // ExtConfigs::FlatToGroundHideExtra && FlatToGround
    const bool doMaskShadow = mask != nullptr && heightMask != nullptr;
    const bool doAlphaBlend = alpha < 255;
    const bool doMultiSel = multiSelected && (!ctx.renderingMap || ctx.renderCurrentLayers);
    const bool doOre = isEmphasizingOre;
    const bool doPlayer = isEmphasizingPlayer;
    const bool doObjectOverlap = objectOverlapMask != nullptr;

    BlitTerrainImpl(ctx, x, y, subTile, newPal, alpha, mask, heightMask, height, objectOverlapMask,
                    flatToGround, doMaskShadow, doAlphaBlend, doMultiSel, doOre, doPlayer,
                    doObjectOverlap, selColor, playerOpacity, playerColor, oreColor, oreOpacity);
}

void BlitSHPTransparent(BlitContext& ctx, int x, int y, const IndexedImage& pd, const Palette* newPal,
                        uint8_t alpha, Bgr houseColor, int extraLightType, bool remap,
                        std::vector<int8_t>* objectOverlapMask)
{
    if (alpha == 0 || !pd.Visible() || ctx.fb.pixels == nullptr)
        return;

    if (!ctx.preciseDepth)
        objectOverlapMask = nullptr;

    constexpr int X_OFFSET = 31;
    constexpr int Y_OFFSET = -29;
    constexpr int BPP = 4;

    x += X_OFFSET;
    y += Y_OFFSET;

    const uint8_t* srcBase = pd.pixels.data();
    const int swidth = pd.fullWidth;
    const int sheight = pd.fullHeight;
    const WindowRect& window = ctx.window;

    if (x + swidth < window.left || y + sheight < window.top || x >= window.right || y >= window.bottom)
        return;

    WindowRect srcRect;
    srcRect.right = swidth;
    srcRect.bottom = sheight;
    WindowRect destRect;
    destRect.left = x;
    destRect.top = y;
    destRect.right = x + swidth;
    destRect.bottom = y + sheight;

    // FA2sp quirk: 1 - destRect.left / 1 - destRect.top, not -destRect.left.
    if (destRect.left < 0) srcRect.left = 1 - destRect.left;
    if (destRect.top < 0) srcRect.top = 1 - destRect.top;
    if (x + swidth > window.right)
    {
        srcRect.right = swidth - ((x + swidth) - window.right);
        destRect.right = window.right;
    }
    if (y + sheight > window.bottom)
    {
        srcRect.bottom = sheight - ((y + sheight) - window.bottom);
        destRect.bottom = window.bottom;
    }

    if (srcRect.right <= srcRect.left || srcRect.bottom <= srcRect.top)
        return;

    if (newPal == nullptr)
        newPal = pd.palette;

    // Editor-only emphasis paths stay off (RenderingMap, no current layers).
    const bool isMultiSelected = false;
    const bool isEmphasizingOre = false;

    Bgr houseBGR = houseColor;

    if (ctx.lighting && ctx.palettes != nullptr)
    {
        if (extraLightType >= 500)
        {
            // FA2sp's GetOverlayPalette skips lighting for ore overlays; the
            // ore index ranges are engine data this model does not carry, so the
            // non-ore branch is used (see the report).
            newPal = ctx.palettes->GetOverlayPalette(newPal, ctx.currentCell, extraLightType - 500, false);
        }
        else if (extraLightType > -100)
        {
            newPal = ctx.palettes->GetObjectPalette(newPal, houseBGR, remap, ctx.currentCell, false, extraLightType);
        }
    }
    else if (ctx.palettes != nullptr)
    {
        newPal = ctx.palettes->GetPalette(newPal, houseBGR, remap);
    }

    if (newPal == nullptr)
        return;

    const bool doAlphaBlend = alpha < 255;
    const bool doMultiSel = isMultiSelected && (!ctx.renderingMap || ctx.renderCurrentLayers);
    const bool doOre = isEmphasizingOre;

    Framebuffer& fb = ctx.fb;
    const DdbBoundary& boundary = ctx.boundary;
    uint8_t* dst = fb.pixels;
    uint8_t* destBase = dst + destRect.top * boundary.pitch + destRect.left * BPP;
    uint8_t* surfaceEnd = dst + boundary.pitch * boundary.height;

    for (int row = srcRect.top; row < srcRect.bottom; ++row)
    {
        const ValidRange range = RowRange(pd, row);
        const int left = std::max(static_cast<int>(range.First), srcRect.left);
        const int right = std::min(static_cast<int>(range.Last), srcRect.right - 1);
        if (left > right)
            continue;

        const uint8_t* srcPtr = srcBase + row * swidth + left;
        uint8_t* destPtr = destBase + row * boundary.pitch + left * BPP;

        for (int col = left; col <= right; ++col, ++srcPtr, destPtr += BPP)
        {
            if (destRect.left + col < 0)
                continue;

            const uint8_t pixelValue = *srcPtr;
            if (pixelValue == 0)
                continue;

            if (destPtr + BPP > surfaceEnd)
                break;

            Bgr c = newPal->Data[pixelValue];

            if (objectOverlapMask != nullptr)
            {
                const int wx = destRect.left + col;
                const int wy = destRect.top + row;
                if (wx >= window.left && wx < window.right && wy >= window.top && wy < window.bottom)
                {
                    const int index = wx - window.left + (wy - window.top) * (window.right - window.left);
                    // FA2sp stores the short height into a char - truncated here too.
                    (*objectOverlapMask)[static_cast<size_t>(index)] =
                        static_cast<int8_t>(ctx.currentCell.height);
                }
            }

            if (doAlphaBlend)
            {
                const Bgr ori = *reinterpret_cast<const Bgr*>(destPtr);
                c.B = static_cast<uint8_t>(alphaBlendTable[c.B][alpha] + alphaBlendTable[ori.B][255 - alpha]);
                c.G = static_cast<uint8_t>(alphaBlendTable[c.G][alpha] + alphaBlendTable[ori.G][255 - alpha]);
                c.R = static_cast<uint8_t>(alphaBlendTable[c.R][alpha] + alphaBlendTable[ori.R][255 - alpha]);
            }

            if (doMultiSel)
            {
                // Unreachable in the map renderer; kept so the structure matches.
            }

            if (doOre)
            {
                // Unreachable in the map renderer; kept so the structure matches.
            }

            std::memcpy(destPtr, &c, BPP);
        }
    }
}

void BlitSHPTransparent_Building(BlitContext& ctx, int x, int y, const IndexedImage& pd,
                                 const Palette* newPal, uint8_t alpha)
{
    if (alpha == 0 || !pd.Visible() || ctx.fb.pixels == nullptr)
        return;

    constexpr int X_OFFSET = 31;
    constexpr int Y_OFFSET = -29;
    constexpr int BPP = 4;

    x += X_OFFSET;
    y += Y_OFFSET;

    const uint8_t* src = pd.pixels.data();
    const uint8_t* opacity = pd.opacity.empty() ? nullptr : pd.opacity.data();
    const int swidth = pd.fullWidth;
    const int sheight = pd.fullHeight;
    const bool hasPerPixelOpacity = opacity != nullptr;
    const WindowRect& window = ctx.window;

    if (x + swidth < window.left || y + sheight < window.top)
        return;
    if (x >= window.right || y >= window.bottom)
        return;

    WindowRect srcRect;
    srcRect.right = swidth;
    srcRect.bottom = sheight;
    WindowRect destRect;
    destRect.left = x;
    destRect.top = y;
    destRect.right = x + swidth;
    destRect.bottom = y + sheight;
    if (destRect.left < 0) srcRect.left = 1 - destRect.left;
    if (destRect.top < 0) srcRect.top = 1 - destRect.top;
    if (x + swidth > window.right)
    {
        srcRect.right = swidth - ((x + swidth) - window.right);
        destRect.right = window.right;
    }
    if (y + sheight > window.bottom)
    {
        srcRect.bottom = sheight - ((y + sheight) - window.bottom);
        destRect.bottom = window.bottom;
    }

    // FA2sp resolves the palette inside this function only when the caller
    // passes none; the ddraw draw pipeline always precomputes it (with the
    // object / rubble / terrain-palette variants), so that is the path ported.
    if (newPal == nullptr)
        newPal = pd.palette;
    if (newPal == nullptr)
        return;

    Framebuffer& fb = ctx.fb;
    const DdbBoundary& boundary = ctx.boundary;
    uint8_t* dst = fb.pixels;
    uint8_t* destBase = dst + destRect.top * boundary.pitch + destRect.left * BPP;
    uint8_t* surfaceEnd = dst + boundary.pitch * boundary.height;

    for (int row = srcRect.top; row < srcRect.bottom; ++row)
    {
        const ValidRange range = RowRange(pd, row);
        int left = range.First;
        int right = range.Last;
        if (left < srcRect.left) left = srcRect.left;
        if (right >= srcRect.right) right = srcRect.right - 1;
        if (left > right)
            continue;

        const uint8_t* srcPtr = src + row * swidth + left;
        uint8_t* destPtr = destBase + row * boundary.pitch + left * BPP;
        const uint8_t* opacityPtr = opacity != nullptr ? (opacity + row * swidth + left) : nullptr;
        for (int col = left; col <= right; ++col, ++srcPtr, ++opacityPtr, destPtr += BPP)
        {
            if (destRect.left + col < 0)
                continue;

            const uint8_t pixelValue = *srcPtr;
            if (pixelValue && destPtr >= dst && destPtr + BPP <= surfaceEnd)
            {
                Bgr c = newPal->Data[pixelValue];
                uint8_t finalAlpha = alpha;
                if (hasPerPixelOpacity && opacityPtr != nullptr)
                {
                    const unsigned int temp = static_cast<unsigned int>(alpha) * (*opacityPtr) / 255u;
                    finalAlpha = static_cast<uint8_t>(temp);
                    if (finalAlpha == 0)
                        continue;
                }
                if (finalAlpha < 255)
                {
                    const Bgr oriColor = *reinterpret_cast<const Bgr*>(destPtr);
                    c.B = static_cast<uint8_t>(alphaBlendTable[c.B][finalAlpha] + alphaBlendTable[oriColor.B][255 - finalAlpha]);
                    c.G = static_cast<uint8_t>(alphaBlendTable[c.G][finalAlpha] + alphaBlendTable[oriColor.G][255 - finalAlpha]);
                    c.R = static_cast<uint8_t>(alphaBlendTable[c.R][finalAlpha] + alphaBlendTable[oriColor.R][255 - finalAlpha]);
                }
                std::memcpy(destPtr, &c, BPP);
            }
        }
    }
}

void BlitSHPTransparent_AlphaImage(BlitContext& ctx, int x, int y, const IndexedImage& pd)
{
    if (!pd.Visible() || ctx.fb.pixels == nullptr)
        return;

    constexpr int X_OFFSET = 31;
    constexpr int Y_OFFSET = -29;
    constexpr int BPP = 4;

    x += X_OFFSET;
    y += Y_OFFSET;

    const uint8_t* srcBase = pd.pixels.data();
    const int swidth = pd.fullWidth;
    const int sheight = pd.fullHeight;
    const WindowRect& window = ctx.window;

    if (x + swidth < window.left || y + sheight < window.top || x >= window.right || y >= window.bottom)
        return;

    WindowRect srcRect;
    srcRect.right = swidth;
    srcRect.bottom = sheight;
    WindowRect destRect;
    destRect.left = x;
    destRect.top = y;
    destRect.right = x + swidth;
    destRect.bottom = y + sheight;

    if (destRect.left < 0) srcRect.left = 1 - destRect.left;
    if (destRect.top < 0) srcRect.top = 1 - destRect.top;
    if (x + swidth > window.right)
    {
        srcRect.right = swidth - ((x + swidth) - window.right);
        destRect.right = window.right;
    }
    if (y + sheight > window.bottom)
    {
        srcRect.bottom = sheight - ((y + sheight) - window.bottom);
        destRect.bottom = window.bottom;
    }

    if (srcRect.right <= srcRect.left || srcRect.bottom <= srcRect.top)
        return;

    Framebuffer& fb = ctx.fb;
    const DdbBoundary& boundary = ctx.boundary;
    uint8_t* dst = fb.pixels;
    uint8_t* destBase = dst + destRect.top * boundary.pitch + destRect.left * BPP;
    uint8_t* surfaceEnd = dst + boundary.pitch * boundary.height;

    // FA2sp iterates the whole clipped rect here, not pPixelValidRanges.
    for (int row = srcRect.top; row < srcRect.bottom; ++row)
    {
        const int left = srcRect.left;
        const int right = srcRect.right - 1;
        if (left > right)
            continue;

        const uint8_t* srcPtr = srcBase + row * swidth + left;
        uint8_t* destPtr = destBase + row * boundary.pitch + left * BPP;

        for (int col = left; col <= right; ++col, ++srcPtr, destPtr += BPP)
        {
            if (destRect.left + col < 0)
                continue;

            const uint8_t pixelValue = *srcPtr;
            // 127 is the "gap" index of an alpha image; note this "continue"s
            // instead of breaking when the surface is exhausted (FA2sp quirk).
            if (pixelValue == 127 || destPtr + BPP > surfaceEnd)
                continue;

            const Bgr ori = *reinterpret_cast<const Bgr*>(destPtr);
            Bgr c;
            const int factor = pixelValue * 2;
            c.B = static_cast<uint8_t>(std::min((ori.B * factor) >> 8, 255));
            c.G = static_cast<uint8_t>(std::min((ori.G * factor) >> 8, 255));
            c.R = static_cast<uint8_t>(std::min((ori.R * factor) >> 8, 255));
            std::memcpy(destPtr, &c, BPP);
        }
    }
}

void MaskShadowPixels(const WindowRect& window, int x, int y, const IndexedImage& pd,
                      std::vector<uint8_t>& mask, std::vector<uint8_t>& heightMask, uint8_t height,
                      bool preciseDepth)
{
    if (!pd.Visible() || mask.empty())
        return;

    constexpr int X_OFFSET = 31;
    constexpr int Y_OFFSET = -29;

    x += X_OFFSET;
    y += Y_OFFSET;

    const int swidth = pd.fullWidth;
    const int sheight = pd.fullHeight;

    if (x + swidth < window.left || y + sheight < window.top || x >= window.right || y >= window.bottom)
        return;

    WindowRect srcRect;
    srcRect.right = swidth;
    srcRect.bottom = sheight;
    WindowRect destRect;
    destRect.left = x;
    destRect.top = y;
    destRect.right = x + swidth;
    destRect.bottom = y + sheight;

    // Note: unlike the blitters, this one clips against window.left/top
    // directly (there is no 1 - ... quirk here in the original either).
    if (destRect.left < window.left)
        srcRect.left = window.left - destRect.left;
    if (destRect.top < window.top)
        srcRect.top = window.top - destRect.top;
    if (destRect.right > window.right)
        srcRect.right -= destRect.right - window.right;
    if (destRect.bottom > window.bottom)
        srcRect.bottom -= destRect.bottom - window.bottom;

    const int maskWidth = window.right - window.left;
    const uint8_t* src = pd.pixels.data();

    for (int row = srcRect.top; row < srcRect.bottom; ++row)
    {
        const ValidRange range = RowRange(pd, row);
        const int left = std::max(static_cast<int>(range.First), srcRect.left);
        const int right = std::min(static_cast<int>(range.Last), srcRect.right - 1);
        if (left > right)
            continue;

        const uint8_t* srcPtr = src + row * swidth + left;
        const int dy = destRect.top + row - window.top;
        const int dxBase = destRect.left + left - window.left;

        uint8_t* maskPtr = mask.data() + dy * maskWidth + dxBase;
        uint8_t* heightPtr = heightMask.empty() ? nullptr : (heightMask.data() + dy * maskWidth + dxBase);

        for (int col = left; col <= right; ++col)
        {
            const uint8_t pixel = *srcPtr++;
            if (!pixel)
            {
                ++maskPtr;
                if (heightPtr != nullptr)
                    ++heightPtr;
                continue;
            }

            *maskPtr++ = 1;
            if (preciseDepth && heightPtr != nullptr)
                *heightPtr++ = height;
        }
    }
}

void DrawShadowMask(Framebuffer& fb, const DdbBoundary& boundary, const WindowRect& window,
                    const std::vector<uint8_t>& mask, const std::vector<uint8_t>& shadowHeightMask,
                    const std::vector<int>& cellHeightMask, bool preciseDepth)
{
    if (fb.pixels == nullptr || mask.empty())
        return;

    constexpr int BPP = 4;
    constexpr uint8_t ALPHA = 128;
    constexpr int KEEP = 255 - ALPHA;

    const int maskWidth = window.right - window.left;
    const int maskHeight = window.bottom - window.top;

    uint8_t* base = fb.pixels;
    const int width = boundary.width;
    const int height = boundary.height;

    // attenuationFactors: 256, 127, 63, 31, 15, 7, 3, 1, 0, ...
    static const std::vector<unsigned short> factors = []() {
        std::vector<unsigned short> out(256, 0);
        unsigned int factor = 256;
        for (int i = 0; i < 256; ++i)
        {
            out[static_cast<size_t>(i)] = static_cast<unsigned short>(factor);
            factor = (factor * static_cast<unsigned int>(KEEP)) / 255;
        }
        return out;
    }();

    for (int y = 0; y < maskHeight; ++y)
    {
        const int dy = window.top + y;
        if (static_cast<unsigned>(dy) >= static_cast<unsigned>(height))
            continue;

        uint8_t* destLine = base + dy * boundary.pitch + window.left * BPP;
        const uint8_t* maskPtr = mask.data() + y * maskWidth;
        const uint8_t* shadowPtr = shadowHeightMask.empty() ? nullptr : (shadowHeightMask.data() + y * maskWidth);
        const int* cellPtr = cellHeightMask.empty() ? nullptr : (cellHeightMask.data() + y * maskWidth);

        for (int x = 0; x < maskWidth; ++x)
        {
            const uint8_t count = maskPtr[x];
            if (count == 0)
                continue;

            const int dx = window.left + x;
            if (static_cast<unsigned>(dx) >= static_cast<unsigned>(width))
                continue;

            if (preciseDepth && cellPtr != nullptr && shadowPtr != nullptr)
            {
                if (cellPtr[x] > 30 * shadowPtr[x] + 30)
                    continue;
            }

            uint8_t* dest = destLine + x * BPP;
            Bgr* color = reinterpret_cast<Bgr*>(dest);

            const unsigned short factor = factors[count];
            color->R = static_cast<uint8_t>((color->R * factor) >> 8);
            color->G = static_cast<uint8_t>((color->G * factor) >> 8);
            color->B = static_cast<uint8_t>((color->B * factor) >> 8);
        }
    }
}

}   // namespace mrender
