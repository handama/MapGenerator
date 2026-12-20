#include "pch.h"
#undef min
#undef max
// ============================================================================
// MapRenderDraw.cpp - DrawScene, the FA2sp draw pipeline (ddraw path).
//
// Port of FA2sp\Ext\CIsoView\Body.DrawObjects.cpp:DrawMap for the map-render
// mode only: no selection, no celltags / waypoints / annotations, no paste
// preview, no editor UI. The layers and their order are the ones analysed in
//   docs/ renderer design document section 3:
//
//   loop0  build visibleCells (X+Y ascending, X ascending)
//   loop1  tiles + the RedrawTerrain flags
//   loop2  smudges (bottom pass)
//   loop3  objects + shadow mask collection (see the report for what is not
//          covered), then compose + DrawShadowMask
//   loop4  redrawn tiles + attached tile animations + smudges + overlays (bridge lift) + terrain objects +
//          building diamond strips + units + aircraft + infantry (2..0)
//   tail   alpha images
//
// plus the LocalSize / full-map crop maths of CFinalSunDlg::Body.cpp:1018-1211
// and the (-1,+15) composite shift of the surface -> bitmap copy
// (CIsoView::Body.cpp:5849-5890).
// ============================================================================

#include "MapRenderDraw.h"

#include "MapGenBridgeTiles.h"
#include "MapRenderAssets.h"
#include "MapRenderBlit.h"
#include "MapRenderIni.h"
#include "MapRenderPalette.h"
#include "MapRenderPng.h"

#include <objidl.h>
#include <gdiplus.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <tuple>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace mrender
{
namespace
{
// Body.DrawObjects.cpp
constexpr int kExtraBorder = 15;
constexpr int kExtraBorderBottom = 25;

// CLoadingExt::GBIN_* states.
enum BuildingState
{
    kGbinNormal = 0,
    kGbinRubble = 1,
    kGbinDamaged = 2,
    kGbinGarrisonDamaged = 3,
};

// CFinalSunDlgExt::CurrentLighting: the renderer dialog's lighting options.
int LightingModeFor(RendererLighting lighting)
{
    switch (lighting)
    {
    case RendererLighting::None: return 31000;
    case RendererLighting::LightningStorm: return 31002;
    case RendererLighting::Dominator: return 31003;
    case RendererLighting::Current:
    case RendererLighting::Normal:
    default: return 31001;
    }
}

// ---------------------------------------------------------------------------
// Screen projection: CIsoView::MapCoord2ScreenCoord_Flat / _Height.
// ---------------------------------------------------------------------------
std::wstring DiagnosticsPath(const wchar_t* file)
{
    wchar_t module[MAX_PATH] = {};
    const DWORD length = ::GetModuleFileNameW(nullptr, module, MAX_PATH);
    if (!length || length >= MAX_PATH)
        return file;
    const std::wstring path(module, length);
    return path.substr(0, path.find_last_of(L"\\/") + 1) + file;
}

inline int ScreenX(int x, int y, int wph)
{
    return 30 * (y + wph - x);
}

// ---------------------------------------------------------------------------
// Crop maths (CFinalSunDlg::Body.cpp:1018-1211).
// ---------------------------------------------------------------------------
struct CropRect
{
    int startX = 0;
    int startY = 0;
    int endX = 0;
    int endY = 0;
    int outputW = 0;
    int outputH = 0;
    int drawOffsetX = 0;
    int drawOffsetY = 0;
    bool fullMap = false;
};

CropRect ComputeCrop(const MapModel& map, bool fullMap)
{
    CropRect crop;
    const int width = map.width;
    const int height = map.height;
    const int wph = map.wph > 0 ? map.wph : width + height;

    if (!fullMap)
    {
        // FA2sp falls back to the full map when LocalSize is unusable.
        const int localWidth = std::min(map.localWidth, width);
        const int localHeight = std::min(map.localHeight, height);
        if (localWidth > 0 && localHeight > 0)
        {
            const int mpL = std::max(map.localLeft, 0);
            const int mpT = std::max(map.localTop, 0);
            const int mpW = std::min(map.localWidth, width);
            const int mpH = std::min(map.localHeight, height);
            crop.startY = mpT + mpL - 2;
            crop.startX = width + mpT - mpL - 3;
            crop.endX = width - mpL - mpW + mpT - 3 + mpH + 4;
            crop.endY = mpT + mpL + mpW - 2 + mpH + 4;
        }
        else
        {
            fullMap = true;
        }
    }

    if (fullMap)
    {
        crop.fullMap = true;
        crop.startX = width - 1;
        crop.startY = 0;
        crop.endX = height;
        crop.endY = width + height + 1;
    }

    const int startPointX = ScreenX(crop.startX, crop.startY, wph);
    const int startPointY = 15 * (crop.startX + crop.startY);
    const int endPointX = ScreenX(crop.endX, crop.endY, wph);
    int endPointY = 15 * (crop.endX + crop.endY);
    if (crop.fullMap)
        endPointY -= 15;

    crop.outputW = endPointX - startPointX;
    crop.outputH = endPointY - startPointY;

    // The export copies the rendered back buffer into the bitmap one pixel to
    // the left and fifteen pixels down (CIsoView::Body.cpp:5849-5890); folding
    // that into the draw offsets puts the whole scene, objects included, where
    // the reference image has it.
    crop.drawOffsetX = startPointX + 1;
    crop.drawOffsetY = startPointY - (crop.fullMap ? 0 : 15);
    return crop;
}

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
Bgr ToBgr(int colorref)
{
    Bgr c;
    c.R = static_cast<uint8_t>(GetRValue(static_cast<COLORREF>(colorref)));
    c.G = static_cast<uint8_t>(GetGValue(static_cast<COLORREF>(colorref)));
    c.B = static_cast<uint8_t>(GetBValue(static_cast<COLORREF>(colorref)));
    return c;
}

std::string Upper(std::string text)
{
    for (char& c : text)
        c = static_cast<char>(::toupper(static_cast<unsigned char>(c)));
    return text;
}

// CLoadingExt::GetVehicleOrAircraftFileID / GetTerrainOrSmudgeFileID:
// rules `Image=` then art `Image=`.
// CINI::GetString returns the default for a *missing* key but an empty string
// for an empty value ("Image=" on an art section means "use the section name",
// which several stock sections rely on).
std::string ImageIdOf(const IniFile& ini, const std::string& section)
{
    const std::string value = ini.String(section, "Image", std::string());
    return value.empty() ? section : value;
}

// ---------------------------------------------------------------------------
// CncVxlRenderText.dll - the editor's own voxel rasteriser (FA2sp loads it the
// same way through VoxelDrawer). Bound at runtime so the CLI project does not
// need a new import library. The DLL is shipped beside the CLI.
struct VoxelApi
{
    void* (__stdcall* malloc)(unsigned int) = nullptr;
    void (__stdcall* free)(void*) = nullptr;
    void (__stdcall* create)() = nullptr;
    void (__stdcall* setMaxFacing)(unsigned int) = nullptr;
    void (__stdcall* setLightingSource)(float, float, float) = nullptr;
    bool (__stdcall* loadVpl)(const unsigned char*) = nullptr;
    bool (__stdcall* loadVxl)(const unsigned char*) = nullptr;
    bool (__stdcall* loadHva)(const unsigned char*) = nullptr;
    bool (__stdcall* prepare)(unsigned int, int, int, int, int, bool, float, float) = nullptr;
    void (__stdcall* getImageFrame)(unsigned int, int*, int*, int*, int*) = nullptr;
    bool (__stdcall* getImageData)(unsigned int, unsigned char**) = nullptr;
    void (__stdcall* getShadowFrame)(unsigned int, int*, int*, int*, int*) = nullptr;
    bool (__stdcall* getShadowData)(unsigned int, unsigned char**) = nullptr;
    bool (__stdcall* isVxlLoaded)() = nullptr;
    void (__stdcall* clearVxl)() = nullptr;
    bool ready = false;
};

VoxelApi& VoxelDll()
{
    static VoxelApi api;
    static bool tried = false;
    if (tried)
        return api;
    tried = true;

    wchar_t exePath[MAX_PATH] = L"";
    if (::GetModuleFileNameW(nullptr, exePath, MAX_PATH) == 0)
        return api;
    std::wstring dir(exePath);
    const size_t slash = dir.find_last_of(L"\\/");
    if (slash != std::wstring::npos)
        dir.resize(slash);

    const std::wstring dll = dir + L"\\CncVxlRenderText.dll";
    const HMODULE module = ::LoadLibraryW(dll.c_str());
    if (module == nullptr)
    {
        const DWORD error = ::GetLastError();
        char buffer[192] = "";
        std::snprintf(buffer,sizeof(buffer),"Voxel rendering unavailable. CncVxlRenderText.dll (Windows error %lu)%s\n",
            static_cast<unsigned long>(error),error == ERROR_BAD_EXE_FORMAT
                ? " needs the same architecture as MapGeneratorCli.exe" : "");
        ::OutputDebugStringA(buffer);
        std::fputs(buffer,stderr);
        return api;
    }

    // The DLL exports __stdcall names decorated as _CncImgXxx@N (32-bit), so
    // both the plain and the decorated spelling are tried.
    const auto bind = [module](auto& target, const char* name, const int argBytes) {
        FARPROC proc = ::GetProcAddress(module, name);
        if (proc == nullptr)
        {
            char decorated[64] = "";
            std::snprintf(decorated, sizeof(decorated), "_%s@%d", name, argBytes);
            proc = ::GetProcAddress(module, decorated);
        }
        target = reinterpret_cast<std::decay_t<decltype(target)>>(proc);
    };
    bind(api.malloc, "CncImgMalloc", 4);
    bind(api.free, "CncImgFree", 4);
    bind(api.create, "CncImgCreate", 0);
    bind(api.setMaxFacing, "CncImgSetMaxFacing", 4);
    bind(api.setLightingSource, "CncImgSetLightingSource", 12);
    bind(api.loadVpl, "CncImgLoadVPLFile", 4);
    bind(api.loadVxl, "CncImgLoadVXLFile", 4);
    bind(api.loadHva, "CncImgLoadHVAFile", 4);
    bind(api.prepare, "CncImgPrepareVXLCache", 32);
    bind(api.getImageFrame, "CncImgGetImageFrame", 20);
    bind(api.getImageData, "CncImgGetImageData", 8);
    bind(api.getShadowFrame, "CncImgGetShadowImageFrame", 20);
    bind(api.getShadowData, "CncImgGetShadowImageData", 8);
    bind(api.isVxlLoaded, "CncImgIsVXLLoaded", 0);
    bind(api.clearVxl, "CncImgClearCurrentVXL", 0);

    api.ready = api.malloc != nullptr && api.free != nullptr && api.create != nullptr &&
                api.setMaxFacing != nullptr && api.setLightingSource != nullptr &&
                api.loadVpl != nullptr && api.loadVxl != nullptr && api.loadHva != nullptr &&
                api.prepare != nullptr && api.getImageFrame != nullptr &&
                api.getImageData != nullptr;
    return api;
}

const Palette* UnitFallbackPalette()
{
    // Stand-in for Palette::PALETTE_UNIT when a palette file cannot be read
    // (self test, or a broken asset install). A grey ramp keeps the picture
    // readable instead of turning everything black.
    static Palette palette = []() {
        Palette p;
        for (int i = 0; i < 256; ++i)
        {
            p.Data[i].R = static_cast<uint8_t>(i);
            p.Data[i].G = static_cast<uint8_t>(i);
            p.Data[i].B = static_cast<uint8_t>(i);
            p.Data[i].Zero = 0;
        }
        return p;
    }();
    return &palette;
}

// CLoadingExt::SetImageDataSafe / SetValidBufferSafe: per-row valid span plus
// the image's bounding box. (IndexedImage::Rebuild does the same thing, but the
// data half owns that implementation; the draw side is self-contained.)
void RebuildRanges(IndexedImage& image)
{
    const int w = image.fullWidth;
    const int h = image.fullHeight;
    image.ranges.assign(static_cast<size_t>(std::max(h, 0)), ValidRange{});
    if (w <= 0 || h <= 0)
    {
        image.validX = image.validY = 0;
        image.validWidth = image.validHeight = 0;
        image.empty = true;
        return;
    }

    int minX = w;
    int maxX = -1;
    int minY = h;
    int maxY = -1;
    for (int y = 0; y < h; ++y)
    {
        const uint8_t* row = image.pixels.data() + static_cast<size_t>(y) * w;
        int first = -1;
        int last = -1;
        for (int x = 0; x < w; ++x)
        {
            if (row[x] == 0)
                continue;
            if (first < 0)
                first = x;
            last = x;
        }
        if (first < 0)
        {
            image.ranges[static_cast<size_t>(y)].First = static_cast<int16_t>(w - 1);
            image.ranges[static_cast<size_t>(y)].Last = 0;
            continue;
        }
        image.ranges[static_cast<size_t>(y)].First = static_cast<int16_t>(first);
        image.ranges[static_cast<size_t>(y)].Last = static_cast<int16_t>(last);
        minX = std::min(minX, first);
        maxX = std::max(maxX, last);
        minY = std::min(minY, y);
        maxY = std::max(maxY, y);
    }
    if (maxX < 0)
    {
        image.validX = image.validY = 0;
        image.validWidth = image.validHeight = 0;
        image.empty = true;
        return;
    }
    image.validX = static_cast<int16_t>(minX);
    image.validY = static_cast<int16_t>(minY);
    image.validWidth = static_cast<int16_t>(maxX - minX + 1);
    image.validHeight = static_cast<int16_t>(maxY - minY + 1);
    image.empty = false;
}

// CLoadingExt::TrimImageEdges for building art.
void TrimImageEdges(IndexedImage& image)
{
    if (!image.Visible())
        return;
    const int w = image.fullWidth;
    const int h = image.fullHeight;
    int left = w;
    int right = -1;
    int top = h;
    int bottom = -1;
    for (int y = 0; y < h; ++y)
    {
        const uint8_t* row = image.pixels.data() + static_cast<size_t>(y) * w;
        for (int x = 0; x < w; ++x)
        {
            if (row[x] == 0)
                continue;
            left = std::min(left, x);
            right = std::max(right, x);
            top = std::min(top, y);
            bottom = std::max(bottom, y);
        }
    }
    if (right < left || bottom < top)
        return;

    // CLoadingExt::TrimImageEdges crops *symmetrically*:
    //   cropLR = min(minX, W - 1 - maxX), newW = W - cropLR * 2
    // (and the same vertically). An asymmetric crop to the content bounds would
    // shift odd-sized art by ((right - left) / 2) pixels, because the drawing
    // code centres the image on FullWidth / 2.
    const int cropLR = std::min(left, w - 1 - right);
    const int cropTB = std::min(top, h - 1 - bottom);
    if (cropLR == 0 && cropTB == 0)
        return;

    const int newW = w - cropLR * 2;
    const int newH = h - cropTB * 2;
    if (newW <= 0 || newH <= 0)
        return;
    const int left0 = cropLR;
    const int top0 = cropTB;

    IndexedImage trimmed;
    trimmed.fullWidth = static_cast<int16_t>(newW);
    trimmed.fullHeight = static_cast<int16_t>(newH);
    trimmed.pixels.resize(static_cast<size_t>(newW) * newH);
    for (int y = 0; y < newH; ++y)
    {
        const uint8_t* src = image.pixels.data() + static_cast<size_t>(y + top0) * w + left0;
        std::memcpy(trimmed.pixels.data() + static_cast<size_t>(y) * newW, src, static_cast<size_t>(newW));
    }
    if (!image.opacity.empty())
    {
        trimmed.opacity.resize(static_cast<size_t>(newW) * newH);
        for (int y = 0; y < newH; ++y)
        {
            const uint8_t* src = image.opacity.data() + static_cast<size_t>(y + top0) * w + left0;
            std::memcpy(trimmed.opacity.data() + static_cast<size_t>(y) * newW, src,
                        static_cast<size_t>(newW));
        }
    }
    trimmed.palette = image.palette;
    trimmed.clip = image.clip;
    RebuildRanges(trimmed);
    image = std::move(trimmed);
}

struct ShapeLayer
{
    IndexedImage image;
    int x = 0;
    int y = 0;
    int zAdjust = 0;
    bool main = false;
    uint8_t opacity = 255;
    bool remapable = true;
};

int ColorDistance(const Bgr& first, const Bgr& second)
{
    const int r = first.R - second.R;
    const int g = first.G - second.G;
    const int b = first.B - second.B;
    return r * r + g * g + b * b;
}

std::unique_ptr<Palette> MixAnimationPalette(const Palette& body, const Palette& animation)
{
    auto result = std::make_unique<Palette>();
    std::copy_n(body.Data + 16, 16, result->Data + 16);
    struct Color
    {
        Bgr value;
        int count;
        float hue;
    };
    std::vector<Color> colors;
    for (const Palette* source : {&body, &animation})
    {
        for (int index = 1; index < 256; ++index)
        {
            if (index >= 16 && index < 32)
                continue;
            const auto& pixel = source->Data[index];
            const auto match = std::find_if(colors.begin(), colors.end(), [&](const Color& color) {
                return ColorDistance(pixel, color.value) <= 9;
            });
            if (match != colors.end())
            {
                ++match->count;
                continue;
            }
            const float r = pixel.R / 255.f;
            const float g = pixel.G / 255.f;
            const float b = pixel.B / 255.f;
            const float high = std::max({r, g, b});
            const float delta = high - std::min({r, g, b});
            float hue = 0;
            if (delta > 0.0001f)
            {
                if (high == r)
                    hue = std::fmod((g - b) / delta, 6.f);
                else if (high == g)
                    hue = (b - r) / delta + 2.f;
                else
                    hue = (r - g) / delta + 4.f;
                hue *= 60.f;
                if (hue < 0)
                    hue += 360.f;
            }
            colors.push_back({pixel, 1, hue});
        }
    }
    std::sort(colors.begin(), colors.end(), [](const Color& a, const Color& b) { return a.hue < b.hue; });
    int weight = 0;
    for (const auto& color : colors)
        weight += color.count;

    size_t color = 0;
    int prior = 0, index = 1;
    for (int i = 0; i < 224; ++i)
    {
        const int threshold = weight * i / 224;
        while (color + 1 < colors.size() && prior + colors[color].count <= threshold)
            prior += colors[color++].count;
        if (index == 16)
            index = 32;
        result->Data[index++] = colors[color].value;
    }
    return result;
}

void RemapAnimationPalette(IndexedImage& image, const Palette& oldPalette, const Palette& palette, bool remapable)
{
    std::array<uint8_t, 256> lookup{};
    for (int i = 1; i < 256; ++i)
    {
        if (remapable && i >= 16 && i < 32)
        {
            lookup[i] = static_cast<uint8_t>(i);
            continue;
        }
        int nearest = INT_MAX;
        for (int j = 1; j < 256; ++j)
        {
            if (j >= 16 && j < 32)
                continue;
            const int distance = ColorDistance(oldPalette.Data[i], palette.Data[j]);
            if (distance < nearest)
            {
                nearest = distance;
                lookup[i] = static_cast<uint8_t>(j);
            }
        }
    }
    for (auto& pixel : image.pixels)
        pixel = lookup[pixel];
    image.palette = &palette;
}

IndexedImage UnionShapeLayers(std::vector<ShapeLayer>& layers, const Palette* palette, bool sort, bool shadow)
{
    IndexedImage out;
    out.palette = palette;
    if (layers.empty())
        return out;
    const bool translucent = !shadow && std::any_of(layers.begin(), layers.end(),
        [](const ShapeLayer& layer) { return layer.opacity != 255 || !layer.image.opacity.empty(); });
    if (layers.size() == 1 && layers.front().x == 0 && layers.front().y == 0)
    {
        out = std::move(layers.front().image);
        out.palette = palette;
        if (translucent && out.opacity.empty())
            out.opacity.assign(out.pixels.size(), layers.front().opacity);
        return out;
    }

    int width = 0, height = 0;
    for (const auto& layer : layers)
    {
        width = std::max(width, layer.image.fullWidth + 2 * std::abs(layer.x));
        height = std::max(height, layer.image.fullHeight + 2 * std::abs(layer.y));
    }
    if (width > INT16_MAX || height > INT16_MAX)
        return out;
    out.fullWidth = static_cast<int16_t>(width);
    out.fullHeight = static_cast<int16_t>(height);
    out.pixels.assign(static_cast<size_t>(width) * height, 0);
    if (translucent)
        out.opacity.assign(out.pixels.size(), 0);

    const auto bottom = [](const ShapeLayer& layer) {
        return layer.image.empty ? -1 : layer.image.validY + layer.image.validHeight - 1;
    };
    if (sort && std::any_of(layers.begin(), layers.end(), [](const ShapeLayer& layer) { return layer.main; }))
    {
        std::sort(layers.begin(), layers.end(), [&](const ShapeLayer& first, const ShapeLayer& second) {
            const int a = bottom(first) - first.zAdjust;
            const int b = bottom(second) - second.zAdjust;
            return a == b ? first.main < second.main : a < b;
        });
    }

    bool lastRemapable = true;
    for (const auto& layer : layers)
    {
        const auto& image = layer.image;
        const int left = width / 2 - image.fullWidth / 2 + layer.x;
        const int top = height / 2 - image.fullHeight / 2 + layer.y;
        for (int y = 0; y < image.fullHeight; ++y)
        {
            for (int x = 0; x < image.fullWidth; ++x)
            {
                const size_t src = static_cast<size_t>(y) * image.fullWidth + x;
                const uint8_t pixel = image.pixels[src];
                if (!pixel)
                    continue;
                const size_t index = static_cast<size_t>(y + top) * width + x + left;
                auto& dst = out.pixels[index];
                const uint8_t opacity = image.opacity.empty() ? layer.opacity : image.opacity[src];
                if (translucent)
                    out.opacity[index] = static_cast<uint8_t>(opacity + out.opacity[index] * (255 - opacity) / 255);
                if (shadow || !dst || opacity == 255)
                {
                    dst = pixel;
                    continue;
                }
                const bool srcPlayer = layer.remapable && pixel >= 16 && pixel <= 31;
                const bool dstPlayer = lastRemapable && dst >= 16 && dst <= 31;
                const float alpha = opacity / 255.0f;
                if (srcPlayer && dstPlayer)
                    dst = static_cast<uint8_t>(std::clamp(static_cast<int>((1.f - alpha) * dst + alpha * pixel + 0.5f), 16, 31));
                else if (srcPlayer)
                    dst = pixel;
                else if (!dstPlayer && palette)
                {
                    const auto& bg = palette->Data[dst];
                    const auto& fg = palette->Data[pixel];
                    const float r = (1.f - alpha) * bg.R + alpha * fg.R;
                    const float g = (1.f - alpha) * bg.G + alpha * fg.G;
                    const float b = (1.f - alpha) * bg.B + alpha * fg.B;
                    double nearest = 1e30;
                    for (int k = 0; k < 256; ++k)
                    {
                        if (k >= 16 && k <= 31)
                            continue;
                        const double dr = r - palette->Data[k].R;
                        const double dg = g - palette->Data[k].G;
                        const double db = b - palette->Data[k].B;
                        const double distance = dr * dr + dg * dg + db * db;
                        if (distance < nearest)
                        {
                            nearest = distance;
                            dst = static_cast<uint8_t>(k);
                        }
                    }
                }
            }
        }
        lastRemapable = layer.remapable;
    }
    out.Rebuild();
    return out;
}

// CLoadingExt::VXL_Add composites on a fixed 256 x 256 plane.
void AddVoxelPart(IndexedImage& destination, const std::shared_ptr<const IndexedImage>& source, int dx, int dy)
{
    if (!source)
        return;
    for (int y = source->validY; y < source->validY + source->validHeight; ++y)
    {
        if (y + dy < 0 || y + dy >= destination.fullHeight)
            continue;
        const auto& range = source->ranges[y];
        for (int x = range.First; x <= range.Last; ++x)
        {
            const uint8_t pixel = source->pixels[static_cast<size_t>(y) * source->fullWidth + x];
            if (pixel && x + dx >= 0 && x + dx < destination.fullWidth)
                destination.pixels[static_cast<size_t>(y + dy) * destination.fullWidth + x + dx] = pixel;
        }
    }
}

int VoxelTilt(int rampType)
{
    constexpr int tilts[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 5, 6, 7, 8, 9, 10, 11, 12};
    return rampType >= 0 && rampType < static_cast<int>(std::size(tilts)) ? tilts[rampType] : 0;
}

std::pair<float, float> VoxelTiltAngles(int tilt)
{
    constexpr int directions[] = {0, 4, 6, 0, 2, 5, 7, 1, 3, 5, 7, 1, 3};
    if (tilt == 0)
        return {};
    const float angle = tilt < 5 ? 0.387597f : tilt < 9 ? 0.281035f : 0.523599f;
    return {angle, (3.1415927f / 4.0f) * directions[tilt]};
}

// The vehicle turret transform in Matrix3D rotates the FLH offset before
// applying the terrain tilt and projecting onto the voxel plane.
std::pair<int, int> VehicleTurretOffset(int f, int l, int h, int facing, int facings, int tilt)
{
    constexpr double pi = 3.14159265358979323846;
    constexpr double scale = 30.0 * 1.4142135623730951 / 256.0;
    const double angle = ((facing * (32 / facings) + 16) % 32) * (2.0 * pi / 32.0);
    double x = (-f * std::cos(angle) - l * std::sin(angle)) * scale;
    double y = (-f * std::sin(angle) + l * std::cos(angle)) * scale;
    double z = h * scale;
    if (tilt)
    {
        const auto [inclination, direction] = VoxelTiltAngles(tilt);
        const double c = std::cos(static_cast<double>(inclination));
        const double s = std::sin(static_cast<double>(inclination));
        const double cx = std::cos(static_cast<double>(direction));
        const double cy = std::sin(static_cast<double>(direction));
        const double projected = x * cx + y * cy;
        const double diff = projected * (c - 1.0) + z * s;
        x += diff * cx;
        y += diff * cy;
        z = z * c - projected * s;
    }
    return {static_cast<int>(std::floor((x - y) * 0.7071067811865476)),
        static_cast<int>(std::floor((x + y) * 0.3535533905932738 - z * 0.8660254037844386))};
}

struct Foundation
{
    int width = 1;
    int height = 1;
    int realWidth = 1;
    int realHeight = 1;
    std::vector<std::pair<int, int>> occupied;
    std::vector<std::pair<int, int>> bottom;
};

// CMapDataExt::ProcessBuildingType stores the foundation in art coordinates,
// then switches the axes for BottomCoords and the occupied map cells.
Foundation ReadFoundation(const IniFile& art, const std::string& id, const std::string& artId)
{
    Foundation result;
    std::string size = Upper(art.String(artId, "Foundation", "1x1"));
    const bool customArt = size == "CUSTOM";
    if (!customArt)
        size = Upper(art.String(id, "Foundation", size));
    if (size == "CUSTOM")
    {
        const auto& section = customArt ? artId : id;
        result.width = result.realWidth = std::clamp(art.Int(section, "Foundation.X", 1), 1, 256);
        result.height = result.realHeight = std::clamp(art.Int(section, "Foundation.Y", 1), 1, 256);
        for (int i = 0; i < result.width * result.height; ++i)
        {
            const auto* value = art.Get(section, "Foundation." + std::to_string(i));
            if (!value)
                break;
            int x = 0, y = 0;
            sscanf_s(value->c_str(), "%d,%d", &x, &y);
            result.occupied.emplace_back(y, x);
        }
    }
    else if (size == "3X3REFINERY")
    {
        result.width = result.height = result.realWidth = result.realHeight = 3;
        result.occupied = {{0,0}, {0,1}, {0,2}, {1,0}, {1,1}, {2,0}, {2,1}, {2,2}};
    }
    else
    {
        int width = 1, height = 1;
        if (sscanf_s(size.c_str(), "%dX%d", &width, &height) == 2)
        {
            result.width = std::clamp(width, 1, 256);
            result.height = std::clamp(height, 1, 256);
            result.realWidth = width == 0 ? 0 : result.width;
            result.realHeight = height == 0 ? 0 : result.height;
        }
    }

    const bool custom = !result.occupied.empty();
    if (!custom)
        for (int y = 0; y < result.width; ++y)
            for (int x = 0; x < result.height; ++x)
                result.occupied.emplace_back(x, y);
    const auto bottomCell = [&](int column) -> std::pair<int, int> {
        if (column < result.width)
            return {result.height - 1, column};
        return {result.height + result.width - 2 - column, result.width - 1};
    };
    for (int column = 0; column < result.width + result.height - 1; ++column)
    {
        auto cell = bottomCell(column);
        if (custom)
        {
            int search = column;
            for (;;)
            {
                if (std::find(result.occupied.begin(), result.occupied.end(), cell) != result.occupied.end())
                    break;
                if (cell.first > 0 && cell.second > 0)
                {
                    --cell.first;
                    --cell.second;
                }
                else
                {
                    if (search == result.width)
                        break;
                    if (search < result.width)
                        cell = {result.height - 1, ++search};
                    else
                        cell = bottomCell(--search);
                }
            }
        }
        result.bottom.push_back(cell);
    }
    return result;
}

// CLoadingExt::ClipAndLoadBuilding.
void SplitBuildingStrips(const IndexedImage& full, const Foundation& foundation,
                         std::vector<IndexedImage>& out)
{
    const int parts = static_cast<int>(foundation.bottom.size());
    out.clear();
    if (parts == 1 || full.fullWidth <= 0 || full.fullHeight <= 0)
    {
        out.push_back(full);
        out.back().clip.fullWidth = full.fullWidth;
        out.back().clip.leftOffset = 0;
        return;
    }

    const int bottomIdx = foundation.width - 1;
    int left = 0;
    for (int i = 0; i < parts; ++i)
    {
        const auto [coordX, coordY] = foundation.bottom[i];
        int right = (coordY - coordX) * 30 + full.fullWidth / 2;
        if (i >= bottomIdx)
            right += 30;
        if (i == parts - 1)
            right = full.fullWidth;
        right = std::max(0, right);
        const int stripLeft = std::min<int>(left, full.fullWidth);
        const int stripRight = std::min<int>(right, full.fullWidth);
        const int width = std::max(0, stripRight - stripLeft);

        IndexedImage strip;
        strip.fullWidth = static_cast<int16_t>(width);
        strip.fullHeight = full.fullHeight;
        strip.pixels.assign(static_cast<size_t>(width) * static_cast<size_t>(full.fullHeight), 0);
        if (!full.opacity.empty())
            strip.opacity.assign(static_cast<size_t>(width) * static_cast<size_t>(full.fullHeight), 0);
        for (int y = 0; width > 0 && y < full.fullHeight; ++y)
        {
            const uint8_t* src = full.pixels.data() + static_cast<size_t>(y) * full.fullWidth + stripLeft;
            std::memcpy(strip.pixels.data() + static_cast<size_t>(y) * width, src, static_cast<size_t>(width));
            if (!full.opacity.empty())
            {
                const uint8_t* srcOpacity =
                    full.opacity.data() + static_cast<size_t>(y) * full.fullWidth + stripLeft;
                std::memcpy(strip.opacity.data() + static_cast<size_t>(y) * width, srcOpacity,
                            static_cast<size_t>(width));
            }
        }
        strip.palette = full.palette;
        strip.clip.fullWidth = full.fullWidth;
        strip.clip.leftOffset = static_cast<int16_t>(stripLeft);
        RebuildRanges(strip);
        out.push_back(std::move(strip));
        left = right;
    }
}

// ---------------------------------------------------------------------------
// Overlay type data (`[OverlayTypes]` order + art flags).
// ---------------------------------------------------------------------------
struct OverlayInfo
{
    std::string id;
    std::string artId;
    std::string file;
    std::string cellAnim;
    const Palette* palette = nullptr;
    int frameCount = 0;
    int displayLimit = 0;
    bool loaded = false;
    bool wall = false;
    bool veins = false;
    bool crate = false;
    bool tiberium = false;
    bool railRoad = false;
    Rgb radarColor;
};

struct OverlayFrame
{
    std::shared_ptr<const IndexedImage> body;
    std::shared_ptr<const IndexedImage> shadow;
    const Palette* palette = nullptr;
};

const char* OreSection(int overlay)
{
    if (overlay >= 102 && overlay <= 121)
        return "Riparius";
    if (overlay >= 27 && overlay <= 38)
        return "Cruentus";
    if (overlay >= 127 && overlay <= 146)
        return "Vinifera";
    if (overlay >= 147 && overlay <= 166)
        return "Aboreus";
    return nullptr;
}

bool IsFrameworkBridge(int overlay)
{
    return MapGenBridgeTiles::High(overlay) ||
           (MapGenBridgeTiles::Low(overlay) && !MapGenBridgeTiles::LowGap(overlay));
}

Rgb ParseRgb(const std::string& text, Rgb fallback = {})
{
    int r = 0, g = 0, b = 0;
    if (sscanf_s(text.c_str(), "%d , %d , %d", &r, &g, &b) != 3)
        return fallback;
    return {static_cast<uint8_t>(std::clamp(r, 0, 255)), static_cast<uint8_t>(std::clamp(g, 0, 255)),
            static_cast<uint8_t>(std::clamp(b, 0, 255))};
}

// CIsoView::GetOverlayDrawOffset.
int GetOverlayDrawOffset(const OverlayInfo* info, int overlay, int overlayData)
{
    if (overlay == 0xA7)
        return -49;
    if (info != nullptr && info->veins)
        return -1;
    const bool bridge = overlay == 0x18 || overlay == 0x19 || overlay == 0x3B ||
                        overlay == 0x3C || overlay == 0xED || overlay == 0xEE;
    if (!bridge)
    {
        if (overlay >= 0x27 && overlay <= 0x36)
            return 14;
        if (info != nullptr && info->railRoad)
            return 14;
        if (info != nullptr && info->wall)
            return 3;
        if (info != nullptr && info->crate)
            return 3;
        if (info != nullptr && info->tiberium)
            return 3;
        return 15;
    }
    if (overlayData >= 0x9 && overlayData <= 0x11)
        return -16;
    return -1;
}

bool IsBridgeOverlay(int overlay)
{
    return overlay == 0x18 || overlay == 0x19 || overlay == 0x3B || overlay == 0x3C ||
           overlay == 0xED || overlay == 0xEE;
}

int RampType(const TileSetDb& tiles, int tileIndex, int subIndex)
{
    const auto& list = tiles.tiles;
    if (list.empty())
        return 0;
    if (tileIndex < 0 || tileIndex >= static_cast<int>(list.size()))
        tileIndex = 0;
    const TileType& tile = list[static_cast<size_t>(tileIndex)];
    if (tile.blocks.empty())
        return 0;
    if (subIndex < 0 || subIndex >= static_cast<int>(tile.blocks.size()))
        subIndex = 0;
    return tile.blocks[static_cast<size_t>(subIndex)].rampType;
}

// GetRampYOffset / GetRampExtraHeight with FlatToGround off.
int GetRampYOffset(int rampType)
{
    int heightMultiplier = 0;
    if ((rampType >= 1 && rampType <= 4) || (rampType >= 9 && rampType <= 12) ||
        (rampType >= 17 && rampType <= 20))
        heightMultiplier = 1;
    else if (rampType >= 13 && rampType <= 16)
        heightMultiplier = 2;
    return -heightMultiplier * 15 / 2;
}

int GetRampExtraHeight(int rampType)
{
    if ((rampType >= 1 && rampType <= 4) || (rampType >= 9 && rampType <= 12) ||
        (rampType >= 17 && rampType <= 20))
        return 1;
    if (rampType >= 13 && rampType <= 16)
        return 1;
    return 0;
}

// Renderer::Infantry::OffsetInfantrySubcell.
void OffsetInfantrySubcell(int& x, int& y, int subcell, int rampType)
{
    int side = 3;
    switch (subcell)
    {
    case 2: x += 15; y += 15; side = 1; break;
    case 3: x -= 15; y += 15; break;
    case 4: y += 22; side = 2; break;
    default: y += 15; break;
    }
    static constexpr uint8_t sides[15][4] = {
        {0,1,1,0}, {0,0,1,1}, {1,0,0,1}, {1,1,0,0}, {0,0,1,0},
        {0,0,0,1}, {1,0,0,0}, {0,1,0,0}, {0,1,1,1}, {1,0,1,1},
        {1,1,0,1}, {1,1,1,0}, {0,1,2,1}, {1,0,1,2}, {2,1,0,1},
    };
    if (rampType >= 13)
        y -= 7;
    if (rampType >= 1 && rampType <= 15)
        y -= 15 * sides[rampType - 1][side] / 2;
}

const char* SafeOverlayName(const std::string& value)
{
    return value.c_str();
}

// ---------------------------------------------------------------------------
// One visible cell (CellInfo in Body.DrawObjects.cpp).
// ---------------------------------------------------------------------------
struct VisibleCell
{
    int x = 0;
    int y = 0;
    int screenX = 0;
    int screenY = 0;
    int pos = 0;
    const Cell* cell = nullptr;
    bool aroundRedrawCell = false;
};

// One building diamond strip waiting to be drawn in loop4.
struct PendingBuildingPart
{
    std::shared_ptr<const IndexedImage> image;
    const Palette* palette = nullptr;
    std::string id;
    int drawX = 0;
    int drawY = 0;
    int anchorX = 0;
    bool hasFire = false;
};

struct PendingInsignia
{
    std::shared_ptr<const IndexedImage> image;
    int x = 0, y = 0;
    uint8_t alpha = 255;
};

// ---------------------------------------------------------------------------
// The renderer.
// ---------------------------------------------------------------------------
class SceneRenderer
{
public:
    SceneRenderer(const MapScene& scene, const RenderOptions& options, CropRect crop,
                  std::vector<uint8_t>& framebuffer);

    bool Run(std::string* error);

    int outputWidth() const { return crop_.outputW; }
    int outputHeight() const { return crop_.outputH; }

private:
    void LoadIni();
    void ReadTheaterConfig();
    void BuildLamps();
    void LoadDamageFires();
    std::string FinalLoopAnimation(std::string animation) const;
    void ClearFramebuffer();
    void ProbeTmpCandidates();

    const TileType* TileAt(int index) const;
    const TileBlock* BlockAt(const TileType& tile, int subIndex) const;
    bool IsCellHidden(const Cell& cell) const;
    int LandType(int tileIndex, int subIndex) const;
    const OverlayInfo* OverlayAt(int overlay) const;
    const Palette* TileSetPalette(int tileSet);

    void BuildVisibleCells();
    void DrawFramework();
    bool DrawFrameworkAnnotations(std::string* error);
    void SetOreEmphasis(const Cell& cell);
    void SetTerrainEmphasis(const VisibleCell& info);
    void Loop1Tiles();
    void RedrawTileExtras();
    void Loop2Smudges();
    void Loop3Shadows();
    void Loop4Objects();
    void DrawAttachedTileAnimation(const VisibleCell& info);
    void DrawAlphaImages();
    void QueueInsignia(const std::string& id, int x, int y, int rank, bool translucent = false);
    void DrawInsignias();

    void DrawSmudge(int x, int y, const std::string& id, const VisibleCell& info);
    void DrawTerrainObject(int x, int y, const std::string& id, bool shadow, const VisibleCell& info);
    void CollectBuildingParts(const BuildingRecord& building, const Cell& cell);
    void DrawDamageFires(const PendingBuildingPart& part, const Cell& cell);
    std::pair<IndexedImage, IndexedImage> LoadBuildingLayers(
        const std::string& id, const std::string& artId, int status,
        const std::string& file, int frame, int facing, int facings, const Palette* basePalette);
    void DrawUnit(int x, int y, const UnitRecord& unit, const Cell& cell, const VisibleCell& info,
                  bool shadow);
    void DrawInfantry(int x, int y, const InfantryRecord& infantry, const Cell& cell,
                      const VisibleCell& info, bool shadow);
    void DrawAircraft(int x, int y, const UnitRecord& aircraft, const Cell& cell,
                      const VisibleCell& info, bool shadow);
    void LoadOverlayArt(int index, OverlayInfo& info);
    const OverlayFrame& LoadOverlayFrame(int index, int frame, OverlayInfo& info);
    void DrawOverlay(int cellX, int cellY, const Cell& cell, int screenX, int screenY, bool shadow);
    void DrawImage(int x, int y, const std::shared_ptr<const IndexedImage>& image,
                   const Palette* basePalette, Bgr houseColor, int extraLightType, bool remap,
                   uint8_t alpha, const std::vector<int8_t>* overlapMask);
    void QueueAlphaImage(int x, int y, const std::shared_ptr<const IndexedImage>& image);
    void LogDiagnostics();
    void DebugLog(const char* format, ...);
    std::shared_ptr<const IndexedImage> LoadObjectShp(const std::string& imageId, int frame,
                                                      const Palette* palette, bool allowLetterSwap);
    std::string ResolveObjectShpFile(const std::string& imageId, bool allowLetterSwap,
                                     bool letterFirst = false);
    int ShpFrameCount(const std::string& file);
    std::shared_ptr<const IndexedImage> LoadShadowFrame(const std::string& file, int frame,
                                                       const Palette* palette);
    void MaskObjectShadow(int drawX, int drawY, const IndexedImage& image, int cellHeight,
                          std::vector<uint8_t>& mask);
    std::shared_ptr<const IndexedImage> RenderVoxel(const std::string& imageId, int facing, int facings,
                                                    bool shadow, bool mainBody, int fireAngle = 0, int tilt = 0);
    std::shared_ptr<const IndexedImage> LoadVehicleImage(const std::string& id, int rawFacing,
                                                        int rampType, bool shadow, const Palette*& palette);
    void SetBlitTag(const char* kind, const std::string& id);
    void RecordBlit(int x, int y, int width, int height);
    void RecordShadow(int x, int y, int width, int height);
    void DumpMaskPgm(const char* name, const std::vector<uint8_t>& mask) const;
    void DumpIndexImage(const std::string& artId, int drawX, int drawY, const IndexedImage& image,
                        const Palette* litPalette, int extraLightType);
    void DumpBlitRecords() const;
    std::shared_ptr<const IndexedImage> LoadObjectImage(const std::string& imageId, int frame,
                                                        const Palette* palette, bool allowLetterSwap,
                                                        std::string* resolvedFile, int* frameUsed,
                                                        bool letterFirst = false);
    void OpenDebugLog();

    std::shared_ptr<const IndexedImage> LoadShp(const std::string& file, int frame,
                                                const Palette* palette);
    const Palette* BasePalette(const std::string& artId, const std::string& defaultName);
    const Palette* PaletteByName(const std::string& name);
    std::shared_ptr<const IndexedImage> LoadNamedShp(const std::string& fileBase,
                                                     const char* fallbackExtension, int frame,
                                                     const Palette* palette);

    const MapScene& scene_;
    const RenderOptions& options_;
    CropRect crop_;
    std::vector<uint8_t>& framebuffer_;

    IniFile rules_;
    IniFile editor_;
    IniFile art_;

    char theaterLetter_ = 'T';
    std::string theaterSuffix_;

    int bridgeSet_ = -10;
    int woodBridgeSet_ = -10;
    std::set<int> redrawExtraTileSets_;
    std::set<int> noHeightRedrawTileSets_;
    std::set<std::string> ignoredObjects_;

    std::unique_ptr<PaletteManager> palettes_;
    std::unique_ptr<BlitContext> ctx_;

    std::vector<VisibleCell> visibleCells_;
    std::vector<int> coordToIndex_;

    std::vector<int8_t> objectOverlapMask_;
    std::vector<uint8_t> shadowMask_;
    std::vector<uint8_t> shadowHeightMask_;
    std::vector<uint8_t> shadowMaskBuildingInfantry_;
    std::vector<uint8_t> shadowMaskTerrain_;
    int shadowMaskedTerrain_ = 0;
    int shadowSkippedNoFlag_ = 0;
    int shadowSkippedNoImage_ = 0;
    std::vector<uint8_t> shadowMaskOverlay_;
    std::vector<int> cellHeightMask_;

    std::vector<std::pair<int, int>> redrawCoords_;
    std::unordered_map<int, std::vector<PendingBuildingPart>> buildingParts_;
    std::vector<std::pair<std::pair<int, int>, std::shared_ptr<const IndexedImage>>> alphaImages_;
    std::vector<PendingInsignia> insignias_;
    std::vector<std::shared_ptr<const IndexedImage>> damageFireFrames_;
    std::vector<std::unique_ptr<Palette>> animationPalettes_;

    std::vector<OverlayInfo> overlays_;
    std::unordered_map<uint32_t, OverlayFrame> overlayFrames_;
    std::unordered_map<std::string, const Palette*> paletteCache_;
    std::unordered_map<std::string, std::shared_ptr<const IndexedImage>> imageCache_;
    std::unordered_map<std::string, int> frameCountCache_;
    std::unordered_map<std::string, std::shared_ptr<const IndexedImage>> voxelCache_;
    bool voxelVplLoaded_ = false;
    struct BlitRecord
    {
        const char* kind = "";
        std::string id;
        int x = 0;
        int y = 0;
        int width = 0;
        int height = 0;
    };
    std::vector<BlitRecord> blitRecords_;
    std::vector<BlitRecord> shadowRecords_;
    std::string indexDumpId_;
    int indexDumpCount_ = 0;
    int tileDumpX_ = -1;
    int tileDumpHits_ = 0;
    int tileDumpY_ = -1;
    std::vector<uint8_t> heightMap_;
    bool recordHeights_ = false;
    const char* blitKind_ = nullptr;
    std::string blitId_;
    bool recordObjects_ = false;
    std::set<std::string> missingImages_;

    int64_t imagesDrawn_ = 0;
    int64_t imagesSkipped_ = 0;

    // Diagnostics (RMG_RENDER_DEBUG=1): a per-object trace helps pin down
    // placement problems, the counters stay meaningful without it.
    FILE* debugLog_ = nullptr;
    bool debugLimitReached_ = false;
    int64_t buildingsCollected_ = 0;
    int64_t buildingsSkipped_ = 0;
    int64_t buildingStripsQueued_ = 0;
    int64_t buildingStripsBlitted_ = 0;
    int64_t buildingStripsOnCanvas_ = 0;
    int64_t terrainDrawn_ = 0;
    int64_t terrainSkipped_ = 0;
    int64_t overlaysDrawn_ = 0;
    int64_t overlaysSkipped_ = 0;
    int64_t debugObjectLines_ = 0;
};

SceneRenderer::SceneRenderer(const MapScene& scene, const RenderOptions& options, CropRect crop,
                             std::vector<uint8_t>& framebuffer)
    : scene_(scene), options_(options), crop_(crop), framebuffer_(framebuffer)
{
}

void SceneRenderer::LoadIni()
{
    rules_.Parse(scene_.rulesIni);
    art_.Parse(scene_.artIni);
    editor_.Parse(scene_.faDataIni);

    theaterLetter_ = TheaterSuffixLetter(scene_.map.theater);
    if (theaterLetter_ == 0)
        theaterLetter_ = 'T';

    std::string theater = Upper(scene_.map.theater);
    if (theater == "NEWURBAN")
        theater = "UBN";
    theaterSuffix_ = theater.substr(0, std::min<size_t>(3, theater.size()));

    overlays_.reserve(scene_.overlayTypes.size());
    for (const auto& id : scene_.overlayTypes)
    {
        OverlayInfo info;
        info.id = id;
        info.artId = ImageIdOf(rules_, info.id);
        info.wall = rules_.Bool(info.id, "Wall");
        info.veins = rules_.Bool(info.id, "IsVeins");
        info.crate = rules_.Bool(info.id, "Crate");
        info.tiberium = rules_.Bool(info.id, "Tiberium");
        const std::string name = Upper(rules_.String(info.id, "Name"));
        info.railRoad = rules_.String(info.id, "Land") == "Railroad" ||
            name.find("TRACK") != std::string::npos || name.find("RAIL") != std::string::npos;
        if (const char* mineral = OreSection(static_cast<int>(overlays_.size())))
            info.radarColor = ParseRgb(rules_.String(mineral, "MinimapColor",
                                                    rules_.String(info.id, "RadarColor")));
        overlays_.push_back(std::move(info));
    }
}

void SceneRenderer::ReadTheaterConfig()
{
    // FAData.ini `[RedrawExtraTileSets<suffix>]` /
    // `[NoExtraHeightRedrawTileSets<suffix>]` and the theatre INI's
    // `[General] BridgeSet / WoodBridgeSet`. These live outside the shared data
    // model, so they are read through the public asset interface and degrade to
    // "no such tile set" when the file is unavailable.
    bridgeSet_ = scene_.bridgeSet;
    woodBridgeSet_ = scene_.woodBridgeSet;
    if (const auto* entries = editor_.Entries("RedrawExtraTileSets" + theaterSuffix_))
        for (const auto& entry : *entries)
            redrawExtraTileSets_.insert(std::atoi(entry.second.c_str()));
    if (const auto* entries = editor_.Entries("NoExtraHeightRedrawTileSets" + theaterSuffix_))
        for (const auto& entry : *entries)
            noHeightRedrawTileSets_.insert(std::atoi(entry.second.c_str()));
    if (options_.ignoreObjects)
    {
        const std::string name = "MapRendererIgnoreObjects";
        for (const auto& section : {name, name + theaterSuffix_})
            if (const auto* entries = editor_.Entries(section))
                for (const auto& entry : *entries)
                    ignoredObjects_.insert(entry.second);
    }
}

void SceneRenderer::BuildLamps()
{
    std::vector<LampSource> sources;
    if (palettes_->LightingEnabled())
    {
        for (const BuildingRecord& building : scene_.map.buildings)
        {
            if (!building.poweredOn)
                continue;
            const auto type = scene_.buildingLighting.find(building.typeId);
            if (type == scene_.buildingLighting.end() || !type->second.lamp.Emits())
                continue;

            const auto artId = ImageIdOf(rules_, building.typeId);
            const auto foundation = ReadFoundation(art_, building.typeId, artId);
            sources.push_back(MapLighting::PlaceLamp(type->second.lamp, building.x, building.y,
                                                         foundation.realWidth, foundation.realHeight));
        }
    }

    std::vector<LampTint> lamps;
    PaletteManager::CalculateMapLamps(sources, scene_.map.width, scene_.map.height, scene_.map.wph,
                                      palettes_->LightingMode(), lamps);
    if (debugLog_ != nullptr)
    {
        int maxAmbient = 0;
        int nonZero = 0;
        for (const LampTint& lamp : lamps)
        {
            const int ambient = static_cast<int>(lamp.ambient * 1000.0f);
            if (ambient > maxAmbient)
                maxAmbient = ambient;
            if (ambient != 0)
                ++nonZero;
        }
        DebugLog("[draw] lamps: %zu sources, %d lit cells, max ambient %d/1000\n", sources.size(),
                 nonZero, maxAmbient);
    }
    // RMG_RENDER_LAMPPROBE="x,y;x2,y2": print the computed lamp term and the
    // nearest source for specific cells (the reference's extra light is a
    // +0.164 ambient, so this asks whether that is lamp coverage).
    if (const char* probe = std::getenv("RMG_RENDER_LAMPPROBE"))
    {
        if (std::string(std::getenv("RMG_RENDER_LAMPPROBE")).rfind("sources", 0) == 0)
        {
            for (size_t si = 0; si < sources.size(); ++si)
            {
                const LampSource& source = sources[si];
        DebugLog("[lampsrc] %zu center=(%.1f,%.1f) intensity=%.4f visibility=%d "
                 "tint=(%.3f,%.3f,%.3f)\n",
                 si, static_cast<double>(source.centerX),
                 static_cast<double>(source.centerY),
                 static_cast<double>(source.lamp.intensity),
                 static_cast<int>(source.lamp.visibility),
                 static_cast<double>(source.lamp.tint.red),
                 static_cast<double>(source.lamp.tint.green),
                 static_cast<double>(source.lamp.tint.blue));
            }
        }

        std::string text(probe);
        size_t start = 0;
        while (start < text.size())
        {
            const size_t end = text.find(';', start);
            const std::string item = text.substr(start, end == std::string::npos ? end : end - start);
            int cx = -1;
            int cy = -1;
            if (std::sscanf(item.c_str(), "%d,%d", &cx, &cy) == 2 && cx >= 0 && cy >= 0 &&
                cx < scene_.map.wph && cy < scene_.map.wph)
            {
                const size_t index = static_cast<size_t>(cx) +
                                     static_cast<size_t>(cy) * static_cast<size_t>(scene_.map.wph);
                const float ambient = index < lamps.size() ? lamps[index].ambient : 0.0f;
                double bestDistance = -1.0;
                const LampSource* best = nullptr;
                for (const LampSource& source : sources)
                {
                    const double dx = cx - source.centerX;
                    const double dy = cy - source.centerY;
                    const double distance = dx * dx + dy * dy;
                    if (best == nullptr || distance < bestDistance)
                    {
                        bestDistance = distance;
                        best = &source;
                    }
                }
                DebugLog("[lamp] cell=(%d,%d) ambient=%.4f nearest=(%.1f,%.1f) d2=%.1f "
                         "visibility=%d intensity=%.3f\n",
                         cx, cy, static_cast<double>(ambient),
                         best != nullptr ? static_cast<double>(best->centerX) : 0.0,
                         best != nullptr ? static_cast<double>(best->centerY) : 0.0,
                         static_cast<double>(bestDistance),
                         best != nullptr ? static_cast<int>(best->lamp.visibility) : 0,
                         best != nullptr ? static_cast<double>(best->lamp.intensity) : 0.0);
            }
            if (end == std::string::npos)
                break;
            start = end + 1;
        }
    }
    const int lampMode = std::max(0, options_.lamps);
    if (lampMode == 0)
        lamps.clear();
    palettes_->SetLampMode(lampMode);
    palettes_->SetLamps(std::move(lamps), scene_.map.wph);
}

void SceneRenderer::ProbeTmpCandidates()
{
    // RMG_RENDER_TMPPROBE="name;name;...": decode each named TMP and dump its
    // block 0 index plane (at canvas 0,0 - the scorer places it) together with
    // the ISO palette, so an alternate-art candidate can be scored against the
    // reference crop without any loader hook.
    const char* list = std::getenv("RMG_RENDER_TMPPROBE");
    if (list == nullptr || palettes_ == nullptr)
        return;
    const Palette* isoPal = BasePalette(std::string(), "iso");
    std::string text(list);
    size_t start = 0;
    while (start < text.size())
    {
        const size_t end = text.find(';', start);
        const std::string name = text.substr(start, end == std::string::npos ? end : end - start);
        if (!name.empty())
        {
            std::vector<TileBlock> blocks;
            std::string error;
            if (AssetLayer::Get().LoadTmp(name, blocks, &error) && !blocks.empty() &&
                blocks[0].image)
            {
                IndexedImage plane;
                plane.fullWidth = blocks[0].blockWidth;
                plane.fullHeight = blocks[0].blockHeight;
                plane.pixels = *blocks[0].image;
                if (blocks[0].ranges)
                    plane.ranges = *blocks[0].ranges;
                DumpIndexImage("tmp:" + name, 0, 0, plane, isoPal, -1);
                DebugLog("[tmp] %s blocks=%zu block0=%dx%d xMinExX=%d yMinExY=%d\n", name.c_str(),
                         blocks.size(), blocks[0].blockWidth, blocks[0].blockHeight,
                         blocks[0].xMinusExX, blocks[0].yMinusExY);
            }
            else
            {
                DebugLog("[tmp] %s load failed: %s\n", name.c_str(), error.c_str());
            }
        }
        if (end == std::string::npos)
            break;
        start = end + 1;
    }
}

void SceneRenderer::ClearFramebuffer()
{
    if (!options_.frameMode)
    {
        // DrawMap clears the back buffer to black for normal exports.
        std::memset(framebuffer_.data(), 0, framebuffer_.size());
        return;
    }
    constexpr uint8_t background[] = {38, 34, 28, 0};
    for (size_t i = 0; i < framebuffer_.size(); i += sizeof(background))
        std::memcpy(framebuffer_.data() + i, background, sizeof(background));
}

const TileType* SceneRenderer::TileAt(int index) const
{
    const auto& list = scene_.tiles.tiles;
    if (list.empty())
        return nullptr;
    if (index < 0 || index >= static_cast<int>(list.size()))
        index = 0;   // CMapDataExt::GetSafeTileIndex
    return &list[static_cast<size_t>(index)];
}

const TileBlock* SceneRenderer::BlockAt(const TileType& tile, int subIndex) const
{
    if (subIndex < 0 || subIndex >= static_cast<int>(tile.blocks.size()))
        return nullptr;
    const TileBlock& block = tile.blocks[static_cast<size_t>(subIndex)];
    if (!block.image)
        return nullptr;
    return &block;
}

bool SceneRenderer::IsCellHidden(const Cell& cell) const
{
    // Body.DrawObjects.cpp:1769-1772
    //   isCellHidden = IsHiddenCell(cell) && (!RenderingMap || RenderCurrentLayers)
    // The map export always runs with RenderingMap && !RenderCurrentLayers, so
    // the editor's 50 % "hidden cell" darkening must NOT be applied - doing so
    // darkens every cell under a building, which is exactly the region-shaped
    // -22 level blobs measured over clusters.
    const bool renderingMap = true;
    const bool renderCurrentLayers = false;
    if (renderingMap && !renderCurrentLayers)
        return false;
    if (cell.flag.isHiddenCell)
        return true;
    const TileType* tile = TileAt(cell.IsoTileTypeIndex());
    return tile != nullptr && tile->isHidden;
}

int SceneRenderer::LandType(int tileIndex, int subIndex) const
{
    const TileType* tile = TileAt(tileIndex);
    if (tile == nullptr || tile->blocks.empty())
        return 0;
    if (subIndex < 0 || subIndex >= static_cast<int>(tile->blocks.size()))
        subIndex = 0;
    return tile->blocks[static_cast<size_t>(subIndex)].terrainType;
}

const OverlayInfo* SceneRenderer::OverlayAt(int overlay) const
{
    if (overlay < 0 || overlay >= static_cast<int>(overlays_.size()))
        return nullptr;
    return &overlays_[static_cast<size_t>(overlay)];
}

const Palette* SceneRenderer::TileSetPalette(int tileSet)
{
    // CMapDataExt::TileSetPalettes[set]; every set has an entry in FA2sp (the
    // ISO palette by default), so fall back to set 0 and then to the theatre
    // ISO palette instead of dropping the tile.
    const auto it = scene_.tiles.tileSetPalettes.find(tileSet);
    if (it != scene_.tiles.tileSetPalettes.end() && it->second != nullptr)
        return it->second;
    const auto first = scene_.tiles.tileSetPalettes.find(0);
    if (first != scene_.tiles.tileSetPalettes.end() && first->second != nullptr)
        return first->second;
    return BasePalette(std::string(), "iso");
}

bool SceneRenderer::Run(std::string* error)
{
    InitAlphaTable();
    recordObjects_ = std::getenv("RMG_RENDER_OBJECTS") != nullptr;
    if (const char* indexDump = std::getenv("RMG_RENDER_INDEXDUMP"))
        indexDumpId_ = indexDump;
    recordHeights_ = std::getenv("RMG_RENDER_HEIGHTMAP") != nullptr;
    if (const char* tileDump = std::getenv("RMG_RENDER_TILEDUMP"))
        std::sscanf(tileDump, "%d,%d", &tileDumpX_, &tileDumpY_);
    OpenDebugLog();
    LoadIni();
    ReadTheaterConfig();
    if (!options_.frameMode)
        LoadDamageFires();

    palettes_ = std::make_unique<PaletteManager>(scene_.map.lighting, scene_.rules,
        LightingModeFor(options_.frameMode ? RendererLighting::None : options_.lighting),
        editor_.Bool("ExtConfigs", "LightingPreview.MultUnitColor"));
    if (!options_.frameMode)
        BuildLamps();

    ctx_ = std::make_unique<BlitContext>();
    ctx_->fb.pixels = framebuffer_.data();
    ctx_->fb.width = crop_.outputW;
    ctx_->fb.height = crop_.outputH;
    ctx_->fb.pitch = crop_.outputW * 4;
    ctx_->window.left = 0;
    ctx_->window.top = 0;
    ctx_->window.right = crop_.outputW;
    ctx_->window.bottom = crop_.outputH;
    ctx_->boundary.width = crop_.outputW;
    ctx_->boundary.height = crop_.outputH;
    ctx_->boundary.pitch = crop_.outputW * 4;
    ctx_->palettes = palettes_.get();
    ctx_->preciseDepth = editor_.Bool("ExtConfigs", "PreciseDepthCalculation", true);
    ctx_->lighting = palettes_->LightingEnabled();
    ctx_->renderingMap = true;
    ctx_->renderCurrentLayers = options_.currentLayers;
    ctx_->playerColor = ParseRgb(editor_.String("ExtConfigs", "PlayerLocation.Color"), {255, 0, 0});

    ClearFramebuffer();
    BuildVisibleCells();

    if (options_.frameMode)
    {
        DrawFramework();
        return DrawFrameworkAnnotations(error);
    }

    const size_t maskSize = static_cast<size_t>(crop_.outputW) * static_cast<size_t>(crop_.outputH);
    objectOverlapMask_.assign(maskSize, static_cast<int8_t>(CHAR_MIN));
    shadowMaskBuildingInfantry_.assign(maskSize, 0);
    shadowMaskTerrain_.assign(maskSize, 0);
    shadowMaskOverlay_.assign(maskSize, 0);
    shadowMask_.assign(maskSize, 0);
    shadowHeightMask_.assign(maskSize, 0);
    cellHeightMask_.assign(maskSize, 0);
    if (recordHeights_)
        heightMap_.assign(static_cast<size_t>(crop_.outputW) * crop_.outputH, 0);

    const auto logPixel = [&](const char* pass) {
        if (tileDumpX_ < 0 || tileDumpX_ >= crop_.outputW ||
            tileDumpY_ < 0 || tileDumpY_ >= crop_.outputH)
            return;
        const auto index = static_cast<size_t>(tileDumpY_) * crop_.outputW + tileDumpX_;
        const auto* pixel = framebuffer_.data() + index * 4;
        DebugLog("[pixel] %s rgb=(%u,%u,%u) shadow=%u height=%d\n",
                 pass, pixel[2], pixel[1], pixel[0], shadowMask_[index], cellHeightMask_[index]);
    };
    Loop1Tiles();
    logPixel("terrain");
    RedrawTileExtras();
    logPixel("extra");
    Loop2Smudges();
    logPixel("smudges");
    Loop3Shadows();
    logPixel("shadows");
    Loop4Objects();
    logPixel("objects");
    DrawAlphaImages();
    logPixel("alpha");
    DrawInsignias();

    if (!missingImages_.empty())
    {
        char buffer[128] = "";
        std::snprintf(buffer, sizeof(buffer), "missing image files: %zu (first: %s)\n",
                      missingImages_.size(), SafeOverlayName(*missingImages_.begin()));
        ::OutputDebugStringA(buffer);
    }

    // RMG_RENDER_DEBUG=1 appends the draw summary (and the images that could
    // not be resolved) to maprender.log next to the executable, the same
    // convention the loader uses.
    LogDiagnostics();
    if (recordObjects_)
        DumpBlitRecords();
    if (recordHeights_)
        DumpMaskPgm("maprender_heights.pgm", heightMap_);
    DebugLog("[shadow] terrain masked %d skippedNoFlag %d skippedNoImage %d`n",
             shadowMaskedTerrain_, shadowSkippedNoFlag_, shadowSkippedNoImage_);
    ProbeTmpCandidates();
    return true;
}

// RMG_RENDER_OBJECTS=1: one "kind<TAB>id<TAB>x<TAB>y<TAB>w<TAB>h" line per blit
// in painter order, next to maprender.log, for offline diff attribution.
void SceneRenderer::DumpBlitRecords() const
{
    const std::wstring path = DiagnosticsPath(L"maprender_objects.txt");
    std::FILE* file = nullptr;
    if (::_wfopen_s(&file, path.c_str(), L"wb") != 0 || file == nullptr)
        return;
    for (const BlitRecord& record : blitRecords_)
    {
        std::fprintf(file, "%s\t%s\t%d\t%d\t%d\t%d\n", record.kind, record.id.c_str(), record.x,
                     record.y, record.width, record.height);
    }
    std::fclose(file);

    // Shadows mask a whole object at once and are composed into a separate
    // layer, so they are scored as an overlapping kind rather than owning
    // pixels against the bodies.
    const std::wstring shadowPath = DiagnosticsPath(L"maprender_shadows.txt");
    std::FILE* shadowFile = nullptr;
    if (::_wfopen_s(&shadowFile, shadowPath.c_str(), L"wb") != 0 || shadowFile == nullptr)
        return;
    for (const BlitRecord& record : shadowRecords_)
    {
        std::fprintf(shadowFile, "%s\t%s\t%d\t%d\t%d\t%d\n", record.kind, record.id.c_str(), record.x,
                     record.y, record.width, record.height);
    }
    std::fclose(shadowFile);
}

void SceneRenderer::OpenDebugLog()
{
    char value[8] = "";
    if (::GetEnvironmentVariableA("RMG_RENDER_DEBUG", value, sizeof(value)) == 0 || std::atoi(value) != 1)
        return;

    char path[MAX_PATH] = "";
    if (::GetModuleFileNameA(nullptr, path, MAX_PATH) == 0)
        return;
    if (char* slash = strrchr(path, '\\'))
        slash[1] = '\0';
    strcat_s(path, "maprender.log");
    if (fopen_s(&debugLog_, path, "a") != 0)
        debugLog_ = nullptr;
}

void SceneRenderer::DebugLog(const char* format, ...)
{
    if (debugLog_ == nullptr)
        return;
    va_list args;
    va_start(args, format);
    std::vfprintf(debugLog_, format, args);
    va_end(args);
}

void SceneRenderer::LogDiagnostics()
{
    if (debugLog_ == nullptr)
        return;
    FILE* file = debugLog_;

    std::fprintf(file, "[draw] %dx%d canvas, visible cells %zu, buildings %zu, images drawn %lld, skipped %lld\n",
                 crop_.outputW, crop_.outputH, visibleCells_.size(), scene_.map.buildings.size(),
                 static_cast<long long>(imagesDrawn_), static_cast<long long>(imagesSkipped_));
    std::fprintf(file,
                 "[draw] buildings: collected %lld, skipped %lld, strips queued %lld, blitted %lld, "
                 "on-canvas %lld\n",
                 static_cast<long long>(buildingsCollected_), static_cast<long long>(buildingsSkipped_),
                 static_cast<long long>(buildingStripsQueued_),
                 static_cast<long long>(buildingStripsBlitted_),
                 static_cast<long long>(buildingStripsOnCanvas_));
    std::fprintf(file, "[draw] terrain: drawn %lld, skipped %lld; overlays: drawn %lld, skipped %lld\n",
                 static_cast<long long>(terrainDrawn_), static_cast<long long>(terrainSkipped_),
                 static_cast<long long>(overlaysDrawn_), static_cast<long long>(overlaysSkipped_));
    std::fprintf(file, "[draw] shadow masks: building/inf %zu, terrain %zu, overlay %zu, composed max %d\n",
                 shadowMaskBuildingInfantry_.size(), shadowMaskTerrain_.size(), shadowMaskOverlay_.size(),
                 shadowMask_.empty() ? 0 : *std::max_element(shadowMask_.begin(), shadowMask_.end()));
    {
        // Terrain-object shadow inclusion: masked / skipped-no-flag / skipped-no-image.
        long long covered = 0;
        for (uint8_t v : shadowMaskTerrain_)
            if (v != 0)
                ++covered;
        std::fprintf(file, "[shadow] terrain masked %d skippedNoFlag %d skippedNoImage %d terrainMaskNonZero %lld (%.3f%%)\n",
                     shadowMaskedTerrain_, shadowSkippedNoFlag_, shadowSkippedNoImage_, covered,
                     shadowMaskTerrain_.empty()
                         ? 0.0
                         : 100.0 * static_cast<double>(covered) /
                               static_cast<double>(shadowMaskTerrain_.size()));
    }
    int listed = 0;
    for (const std::string& name : missingImages_)
    {
        std::fprintf(file, "[draw] missing %s\n", name.c_str());
        if (++listed >= 40)
        {
            std::fprintf(file, "[draw] ... %zu missing names total\n", missingImages_.size());
            break;
        }
    }
    std::fclose(file);
    debugLog_ = nullptr;
}

void SceneRenderer::BuildVisibleCells()
{
    const MapModel& map = scene_.map;
    const int wph = map.wph;
    coordToIndex_.assign(static_cast<size_t>(wph) * static_cast<size_t>(wph), 0);

    const int tlX = crop_.startX;
    const int tlY = crop_.startY;
    const int brX = crop_.endX;
    const int brY = crop_.endY;

    const auto isCoordInWindow = [&](int x, int y) {
        return x + y > tlX + tlY - kExtraBorder && x + y < brX + brY + kExtraBorderBottom &&
               x > y + brX - brY - kExtraBorder - 8 && x < y + tlX - tlY + kExtraBorder;
    };

    visibleCells_.clear();
    for (int xPlusY = tlX + tlY - kExtraBorder; xPlusY < brX + brY + kExtraBorderBottom; ++xPlusY)
    {
        for (int column = 0; column < xPlusY; ++column)
        {
            const int x = options_.frameMode ? xPlusY - column - 1 : column;
            const int y = xPlusY - x;
            if (!isCoordInWindow(x, y) || !map.IsCoordInMap(x, y))
                continue;
            const Cell* cell = map.At(x, y);
            if (cell == nullptr)
                continue;
            const_cast<Cell*>(cell)->flag.redrawTerrain = 0;

            VisibleCell info;
            info.x = x;
            info.y = y;
            info.screenX = ScreenX(x, y, wph) - crop_.drawOffsetX;
            info.screenY = 15 * (x + y) - 15 * cell->height - crop_.drawOffsetY;
            info.pos = map.CoordIndex(x, y);
            info.cell = cell;
            coordToIndex_[static_cast<size_t>(x) * static_cast<size_t>(wph) + static_cast<size_t>(y)] =
                static_cast<int>(visibleCells_.size());
            visibleCells_.push_back(info);
        }
    }
}

struct FrameworkVisual
{
    const TileBlock* block = nullptr;
    const Palette* palette = nullptr;
    int tileSet = 0;
};

FrameworkVisual FrameworkArtAt(const MapScene& scene, const Cell& cell)
{
    const auto& tiles = scene.tiles.tiles;
    const auto& starts = scene.tiles.tileSetStarts;
    const auto frameIndex = [&](int set, int offset) {
        if (set < 0 || static_cast<size_t>(set + 1) >= starts.size())
            return -1;
        const int index = starts[set] + offset;
        return index < starts[set + 1] ? index : -1;
    };

    const int tileIndex = cell.IsoTileTypeIndex();
    const auto& tile = tiles[tileIndex >= 0 && static_cast<size_t>(tileIndex) < tiles.size() ? tileIndex : 0];
    const auto* original = cell.tileSubIndex < tile.blocks.size() ? &tile.blocks[cell.tileSubIndex] : nullptr;
    int index = tile.frameModeIndex >= 0 ? tile.frameModeIndex : static_cast<int>(&tile - tiles.data());
    int sub = cell.tileSubIndex;
    if (tile.frameByHeight)
    {
        const int ramp = original ? original->rampType : 0;
        index = ramp ? frameIndex(scene.rampFrameSet, ramp - 1)
                     : frameIndex(scene.heightFrameSet, std::min<int>(cell.height, 14));
        sub = 0;
    }
    if (index >= 0 && static_cast<size_t>(index) < scene.frameworkTiles.size())
    {
        const auto& frame = scene.frameworkTiles[index];
        if (static_cast<size_t>(sub) < frame.blocks.size() && frame.blocks[sub].hasValidImage)
            return {&frame.blocks[sub], tile.frameByHeight ? scene.heightFramePalette : frame.palette, tile.tileSet};
    }
    // Game tiles without framework art keep their original shape.
    return {original, scene.tiles.PaletteForSet(tile.tileSet), tile.tileSet};
}

CropRect FitFrameworkCrop(const MapScene& scene, CropRect crop)
{
    const auto& map = scene.map;
    int left = INT_MAX, top = INT_MAX;
    int right = INT_MIN, bottom = INT_MIN;
    for (int y = 1; y < map.wph; ++y)
        for (int x = 1; x < map.wph; ++x)
        {
            if (!map.IsCoordInMap(x, y))
                continue;
            const auto* cell = map.At(x, y);
            const auto* tile = FrameworkArtAt(scene, *cell).block;
            if (!tile || !tile->hasValidImage)
                continue;
            const int px = ScreenX(x, y, map.wph) + 1 + tile->xMinusExX;
            const int py = 15 * (x + y - cell->height) - 29 + tile->yMinusExY;
            left = std::min(left, px);
            top = std::min(top, py);
            right = std::max(right, px + tile->blockWidth);
            bottom = std::max(bottom, py + tile->blockHeight);
        }
    if (right > left && bottom > top)
    {
        crop.drawOffsetX = left;
        crop.drawOffsetY = top;
        crop.outputW = right - left;
        crop.outputH = bottom - top;
    }
    return crop;
}

void SceneRenderer::DrawFramework()
{
    for (const auto& info : visibleCells_)
    {
        const auto& cell = *info.cell;
        const auto [block, palette, tileSet] = FrameworkArtAt(scene_, cell);
        if (block && block->hasValidImage)
            BlitTerrain(*ctx_, info.screenX - 60 + block->xMinusExX,
                        info.screenY - 30 + block->yMinusExY, *block, palette, 255,
                        nullptr, nullptr, cell.height, nullptr, tileSet, nullptr);
    }

    // Bridge decks form part of the terrain audit and sit over the TMP art.
    for (const auto& info : visibleCells_)
        if (IsFrameworkBridge(info.cell->overlay))
            DrawOverlay(info.x, info.y, *info.cell, info.screenX, info.screenY, false);
}

bool SceneRenderer::DrawFrameworkAnnotations(std::string* error)
{
    using namespace Gdiplus;
    GdiplusStartupInput input;
    ULONG_PTR token = 0;
    if (GdiplusStartup(&token, &input, nullptr) != Ok)
    {
        if (error)
            *error = "could not initialize framework annotations";
        return false;
    }
    {
        Bitmap bitmap(ctx_->fb.width, ctx_->fb.height, ctx_->fb.pitch, PixelFormat32bppRGB, ctx_->fb.pixels);
        Graphics graphics(&bitmap);
        graphics.SetSmoothingMode(SmoothingModeNone);
        const auto diamond = [](int x, int y) {
            return std::array<Point, 4>{{{x + 30, y}, {x + 60, y + 15}, {x + 30, y + 30}, {x, y + 15}}};
        };

        for (const auto& info : visibleCells_)
        {
            const int ore = info.cell->overlay;
            if (!OreSection(ore))
                continue;
            const BYTE alpha = static_cast<BYTE>(65 + 14 * std::min<int>(11, info.cell->overlayData));
            const Color color = ore >= 27 && ore <= 38 ? Color(alpha, 239, 118, 226) : Color(alpha, 255, 186, 30);
            const SolidBrush brush(color);
            const auto points = diamond(info.screenX + 1, info.screenY - 29);
            graphics.FillPolygon(&brush, points.data(), static_cast<INT>(points.size()));
        }

        const auto& map = scene_.map;
        const Rgb teamColors[] = {{111, 235, 249}, {111, 235, 249}, {255, 185, 100}, {190, 147, 255}, {117, 239, 157}};
        const int stepX[] = {-1, 0, 1, 0};
        const int stepY[] = {0, 1, 0, -1};
        for (size_t i = 0; i < scene_.playerRegions.size(); ++i)
        {
            const auto& player = scene_.playerRegions[i];
            if (player.x < 0)
                continue;
            const Rgb ink = teamColors[player.team >= 0 && player.team <= 4 ? player.team : 0];
            const SolidBrush fill(Color(35, ink.R, ink.G, ink.B));
            const Pen border(Color(255, ink.R, ink.G, ink.B), 2.0f);
            std::vector<std::pair<Point, Point>> edges;
            for (const auto& info : visibleCells_)
            {
                if (!player.cells.count(info.pos))
                    continue;
                const auto points = diamond(info.screenX + 1, info.screenY - 29);
                if (!OreSection(info.cell->overlay))
                    graphics.FillPolygon(&fill, points.data(), static_cast<INT>(points.size()));
                for (int edge = 0; edge < 4; ++edge)
                {
                    const int nx = info.x + stepX[edge], ny = info.y + stepY[edge];
                    if (!map.At(nx, ny) || !player.cells.count(map.CoordIndex(nx, ny)))
                        edges.emplace_back(points[edge], points[(edge + 1) % 4]);
                }
            }
            for (const auto& [first, last] : edges)
                graphics.DrawLine(&border, first, last);

            const auto* cell = map.At(player.x, player.y);
            if (!cell)
                continue;
            const int x = ScreenX(player.x, player.y, map.wph) - crop_.drawOffsetX + 31;
            const int y = 15 * (player.x + player.y - cell->height) - crop_.drawOffsetY - 53;
            std::wstring label = L"P" + std::to_wstring(i + 1);
            if (player.team > 0)
                label += L" T" + std::to_wstring(player.team);
            GraphicsPath text;
            StringFormat align;
            align.SetAlignment(StringAlignmentCenter);
            text.AddString(label.c_str(), -1, FontFamily::GenericSansSerif(), FontStyleRegular, 26.0f,
                           PointF(static_cast<REAL>(x), static_cast<REAL>(y)), &align);
            Pen outline(Color(255, 24, 32, 41), 4.0f);
            outline.SetLineJoin(LineJoinRound);
            const SolidBrush foreground(Color(255, 250, 250, 250));
            graphics.SetSmoothingMode(SmoothingModeAntiAlias);
            graphics.DrawPath(&outline, &text);
            graphics.FillPath(&foreground, &text);
            graphics.SetSmoothingMode(SmoothingModeNone);
        }
    }
    GdiplusShutdown(token);
    return true;
}

void SceneRenderer::SetOreEmphasis(const Cell& cell)
{
    ctx_->oreOpacity = 255;
    if (!options_.markOres || options_.frameMode || !OreSection(cell.overlay))
        return;
    if (const auto* overlay = OverlayAt(cell.overlay))
    {
        constexpr uint8_t opacity[] = {177, 166, 154, 143, 131, 119, 108, 96, 85, 73, 61, 50, 38};
        ctx_->oreColor = overlay->radarColor;
        ctx_->oreOpacity = opacity[std::min<size_t>(cell.overlayData, std::size(opacity) - 1)];
    }
}

void SceneRenderer::SetTerrainEmphasis(const VisibleCell& info)
{
    SetOreEmphasis(*info.cell);
    if (!options_.markStartPositions)
        return;
    const auto& players = scene_.playerRegions;
    const auto count = std::count_if(players.begin(), players.end(), [&](const auto& player) {
        return player.x >= 0 && info.x >= player.x - 1 && info.x <= player.x + 2 &&
               info.y >= player.y - 1 && info.y <= player.y + 2;
    });
    constexpr uint8_t opacity[] = {255, 105, 90, 75, 60, 45, 30, 15, 0};
    ctx_->playerOpacity = opacity[count];
}

void SceneRenderer::Loop1Tiles()
{
    const MapModel& map = scene_.map;
    const int wph = map.wph;

    for (VisibleCell& info : visibleCells_)
    {
        Cell& cell = *const_cast<Cell*>(info.cell);
        ctx_->currentCell.x = static_cast<short>(info.x);
        ctx_->currentCell.y = static_cast<short>(info.y);
        ctx_->currentCell.height = static_cast<short>(cell.height);

        if (cell.IsoTileTypeIndex() >= static_cast<int>(scene_.tiles.tiles.size()) &&
            cell.tileIndex != 0xFFFF)
            continue;

        int tileIndex = cell.IsoTileTypeIndex();
        const TileType* tile = TileAt(tileIndex);
        if (tile == nullptr)
            continue;
        const int tileSetOri = tile->tileSet;
        const int tileSubIndex = cell.tileSubIndex;

        const int altImageRaw = cell.flag.altIndex;
        int altImage = altImageRaw;
        if (!tile->altTypes.empty() && altImage > 0)
        {
            altImage = std::min(altImage, static_cast<int>(tile->altTypes.size()));
            if (tile->altTypes[static_cast<size_t>(altImage - 1)])
                tile = tile->altTypes[static_cast<size_t>(altImage - 1)].get();
        }

        const TileBlock* subTile = BlockAt(*tile, tileSubIndex);
        int virtualHeight = cell.height;
        if (subTile != nullptr)
            virtualHeight = cell.height - subTile->yMinusExY / 15;

        // bridge hack
        if (tileSetOri == bridgeSet_ || tileSetOri == woodBridgeSet_)
        {
            const int relativeIdx = cell.IsoTileTypeIndex() -
                                    (tileSetOri >= 0 &&
                                             tileSetOri < static_cast<int>(scene_.tiles.tileSetStarts.size())
                                         ? scene_.tiles.tileSetStarts[static_cast<size_t>(tileSetOri)]
                                         : 0);
            if (((relativeIdx == 0 || relativeIdx == 1) && tileSubIndex != 1) ||
                ((relativeIdx == 3 || relativeIdx == 4) && tileSubIndex != 5) ||
                (11 > relativeIdx && relativeIdx >= 6) || (16 > relativeIdx && relativeIdx >= 11))
                virtualHeight = cell.height;
        }
        if (noHeightRedrawTileSets_.count(tileSetOri) != 0)
            virtualHeight = cell.height;

        // RedrawTerrain: a tall tile pokes into the cells north of it.
        for (int i = 1; i <= 2 + virtualHeight - cell.height + cell.height / 2; ++i)
        {
            if (!map.IsCoordInMap(info.x - i, info.y - i))
                continue;
            const Cell* blocked = map.At(info.x - i, info.y - i);
            if (virtualHeight - blocked->height >= 2 * i ||
                (i == 1 && blocked->flag.redrawTerrain && virtualHeight > blocked->height))
                cell.flag.redrawTerrain = 1;
        }
        for (int i = 0; i <= 2 + virtualHeight - cell.height + cell.height / 2; ++i)
        {
            if (map.IsCoordInMap(info.x - i - 1, info.y - i))
            {
                const Cell* blocked = map.At(info.x - i - 1, info.y - i);
                if (blocked->flag.redrawTerrain && virtualHeight - blocked->height >= 2 * std::max(1, i))
                    cell.flag.redrawTerrain = 1;
            }
            if (map.IsCoordInMap(info.x - i, info.y - i - 1))
            {
                const Cell* blocked = map.At(info.x - i, info.y - i - 1);
                if (blocked->flag.redrawTerrain && virtualHeight - blocked->height >= 2 * std::max(1, i))
                    cell.flag.redrawTerrain = 1;
            }
        }

        if (!cell.flag.redrawTerrain)
        {
            if (subTile != nullptr && subTile->hasValidImage)
            {
                const int x = info.screenX - 60;
                const int y = info.screenY - 30;
                const Palette* pal = TileSetPalette(tileSetOri);
                // RMG_RENDER_TILEDUMP=x,y: describe the tile covering one canvas
                // pixel (cell identity, tile block selection, block geometry).
                if (tileDumpX_ >= 0 && tileDumpHits_ < 12)
                {
                    const int bx0 = x + subTile->xMinusExX + 61;
                    const int by0 = y + subTile->yMinusExY + 1;
                    if (tileDumpX_ >= bx0 && tileDumpX_ < bx0 + subTile->blockWidth &&
                        tileDumpY_ >= by0 && tileDumpY_ < by0 + subTile->blockHeight)
                    {
                        const TileType* type = TileAt(cell.IsoTileTypeIndex());
                        int blockCount = type != nullptr ? static_cast<int>(type->blocks.size()) : -1;
                        int nonZero = 0;
                        for (uint8_t px : *subTile->image)
                            if (px != 0)
                                ++nonZero;
                        DebugLog("[tile] canvas=(%d,%d) cell=(%d,%d) h=%d tileIdx=%d subIdx=%d "
                                 "blocks=%d tileSet=%d alt=%d block=%dx%d xMinExX=%d yMinExY=%d nz=%d\n",
                                 tileDumpX_, tileDumpY_, info.x, info.y, cell.height,
                                 cell.IsoTileTypeIndex(), cell.tileSubIndex, blockCount, tileSetOri,
                                 static_cast<int>(cell.flag.altIndex), subTile->blockWidth,
                                 subTile->blockHeight, subTile->xMinusExX, subTile->yMinusExY, nonZero);
                        for (int bi = 0; bi < blockCount; ++bi)
                        {
                            const TileBlock& block = type->blocks[static_cast<size_t>(bi)];
                            int bnz = 0;
                            if (block.image)
                                for (uint8_t px : *block.image)
                                    if (px != 0)
                                        ++bnz;
                            DebugLog("[tile]   block %d: %dx%d xMinExX=%d yMinExY=%d nz=%d valid=%d\n",
                                     bi, block.blockWidth, block.blockHeight, block.xMinusExX,
                                     block.yMinusExY, bnz, block.hasValidImage ? 1 : 0);
                        }
                        // Enumerate every tile covering the pixel, not just the
                        // first one: LAT/transition stacks several blocks deep.
                        // Also dump the raw index plane + the lit palette the
                        // tile is drawn with, for an offline index inverse solve.
                        {
                            const CellLocation dumpLocation{
                                static_cast<short>(info.x), static_cast<short>(info.y),
                                static_cast<short>(cell.height) };
                            const Palette* litForTile = palettes_ != nullptr
                                                            ? palettes_->GetObjectPalette(
                                                                  pal, Bgr{}, false, dumpLocation)
                                                            : pal;
                            IndexedImage plane;
                            plane.fullWidth = subTile->blockWidth;
                            plane.fullHeight = subTile->blockHeight;
                            plane.pixels = *subTile->image;
                            if (subTile->ranges)
                                plane.ranges = *subTile->ranges;
                            const std::string planeId =
                                "tile" + std::to_string(cell.IsoTileTypeIndex()) + "sub" +
                                std::to_string(cell.tileSubIndex);
                            DumpIndexImage(planeId, bx0, by0, plane, litForTile, -1);
                        }
// Which neighbouring cells' blocks would also cover this pixel?
// A three-way LAT corner blend needs all eight neighbours, while the
// redraw test only scans (x-i, y-i-1).
for (int ndy = -1; ndy <= 1; ++ndy)
{
    for (int ndx = -1; ndx <= 1; ++ndx)
    {
        if (ndx == 0 && ndy == 0)
            continue;
        const Cell* nCell = map.At(info.x + ndx, info.y + ndy);
        if (nCell == nullptr)
            continue;
        const int nTileIndex = nCell->IsoTileTypeIndex();
        const TileType* nTile = TileAt(nTileIndex);
        const TileBlock* nBlock =
            nTile != nullptr ? BlockAt(*nTile, nCell->tileSubIndex) : nullptr;
        if (nBlock == nullptr)
            continue;
        const int nScreenX = 
            ScreenX(info.x + ndx, info.y + ndy, wph) - crop_.drawOffsetX + 
                nBlock->xMinusExX + 61;
        const int nScreenY = 15 * ((info.x + ndx) + (info.y + ndy)) - 
                15 * nCell->height - crop_.drawOffsetY + nBlock->yMinusExY + 1;
        const bool covers = tileDumpX_ >= nScreenX && 
            tileDumpX_ < nScreenX + nBlock->blockWidth && 
            tileDumpY_ >= nScreenY && 
            tileDumpY_ < nScreenY + nBlock->blockHeight;
        DebugLog("[tile]   neighbour (%+d,%+d) cell=(%d,%d) h=%d tileIdx=%d subIdx=%d "
                 "blocks=%d block=%dx%d xMinExX=%d yMinExY=%d set=%d covers=%d\n",
                 ndx, ndy, info.x + ndx, info.y + ndy, nCell->height, nTileIndex,
                 nCell->tileSubIndex,
                 nTile != nullptr ? static_cast<int>(nTile->blocks.size()) : -1,
                 nBlock->blockWidth, nBlock->blockHeight, nBlock->xMinusExX,
                 nBlock->yMinusExY, nTile != nullptr ? nTile->tileSet : -1,
                 covers ? 1 : 0);
    }
}
                        if (++tileDumpHits_ >= 12)
                            tileDumpX_ = -1;
                    }
                }
                SetTerrainEmphasis(info);
                BlitTerrain(*ctx_, x + subTile->xMinusExX, y + subTile->yMinusExY, *subTile, pal,
                            IsCellHidden(cell) ? 128 : 255, nullptr, nullptr, cell.height,
                            &cellHeightMask_, tileSetOri, nullptr);
                // RMG_RENDER_HEIGHTMAP=1: record which source cell height owns each
                // pixel, so the diff can be bucketed by height offline.
                if (recordHeights_ && !heightMap_.empty())
                {
                    const int bx = x + subTile->xMinusExX + 61;
                    const int by = y + subTile->yMinusExY + 1;
                    for (int row = 0; row < subTile->blockHeight; ++row)
                    {
                        const int py = by + row;
                        if (py < 0 || py >= crop_.outputH)
                            continue;
                        for (int col = 0; col < subTile->blockWidth; ++col)
                        {
                            const int px = bx + col;
                            if (px < 0 || px >= crop_.outputW)
                                continue;
                            heightMap_[static_cast<size_t>(py) * crop_.outputW + px] =
                                static_cast<uint8_t>(std::min(255, std::max(0, static_cast<int>(cell.height))));
                        }
                    }
                }
                if (redrawExtraTileSets_.count(tileSetOri) != 0)
                    redrawCoords_.emplace_back(info.x, info.y);
            }
        }
        else
        {
            // Walk the cells south-east of a raised tile and mark the ones whose
            // extra art would be hidden by it.
            for (int i = 1; i <= 2; ++i)
            {
                if (!map.IsCoordInMap(info.x + i, info.y + i))
                    continue;
                const Cell* nextCell = map.At(info.x + i, info.y + i);
                if (nextCell == nullptr || nextCell->flag.redrawTerrain)
                    continue;
                const TileType* nextTile = TileAt(nextCell->IsoTileTypeIndex());
                if (nextTile == nullptr)
                    continue;
                int nextAlt = nextCell->flag.altIndex;
                if (!nextTile->altTypes.empty() && nextAlt > 0)
                {
                    nextAlt = std::min(nextAlt, static_cast<int>(nextTile->altTypes.size()));
                    if (nextTile->altTypes[static_cast<size_t>(nextAlt - 1)])
                        nextTile = nextTile->altTypes[static_cast<size_t>(nextAlt - 1)].get();
                }
                const TileBlock* nextSub = BlockAt(*nextTile, nextCell->tileSubIndex);
                if (nextSub == nullptr)
                    continue;
                if (-nextSub->yMinusExY - 30 * i - (cell.height - nextCell->height) * 15 >= 0)
                {
                    const_cast<Cell*>(nextCell)->flag.redrawTerrain = 1;
                    for (int j = 1; j <= 2; ++j)
                    {
                        const int coords[3][2] = { { info.x + i + j, info.y + i + j },
                                                   { info.x + i + j + 1, info.y + i + j },
                                                   { info.x + i + j, info.y + i + j + 1 } };
                        for (const auto& coord : coords)
                        {
                            if (!map.IsCoordInMap(coord[0], coord[1]))
                                continue;
                            const Cell* nextNext = map.At(coord[0], coord[1]);
                            if (nextNext->height - nextCell->height >= 2 * j ||
                                (j == 1 && nextNext->height > nextCell->height))
                                const_cast<Cell*>(nextNext)->flag.redrawTerrain = 1;
                        }
                    }
                    continue;
                }
            }
        }

        if (cell.flag.redrawTerrain)
        {
            for (int dx = -3; dx <= 3; ++dx)
            {
                for (int dy = -3; dy <= 3; ++dy)
                {
                    if (dx + dy > 0)
                        continue;
                    const int nx = info.x + dx;
                    const int ny = info.y + dy;
                    if (!map.IsCoordInMap(nx, ny))
                        continue;
                    if (nx < 0 || ny < 0 || nx >= wph || ny >= wph)
                        continue;
                    const int neighborIndex =
                        coordToIndex_[static_cast<size_t>(nx) * static_cast<size_t>(wph) + static_cast<size_t>(ny)];
                    if (neighborIndex > 0 && neighborIndex < static_cast<int>(visibleCells_.size()))
                        visibleCells_[static_cast<size_t>(neighborIndex)].aroundRedrawCell = true;
                }
            }
        }
    }
}

void SceneRenderer::RedrawTileExtras()
{
    for (const auto& [x, y] : redrawCoords_)
    {
        const auto* cell = scene_.map.At(x, y);
        if (!cell)
            continue;
        const auto* tile = TileAt(cell->IsoTileTypeIndex());
        if (!tile)
            continue;
        if (cell->flag.altIndex && !tile->altTypes.empty())
            tile = tile->altTypes[std::min<size_t>(cell->flag.altIndex, tile->altTypes.size()) - 1].get();
        const auto* block = BlockAt(*tile, cell->tileSubIndex);
        if (!block || !block->extraImage)
            continue;
        const auto index = coordToIndex_[static_cast<size_t>(x) * scene_.map.wph + y];
        const auto& info = visibleCells_[index];
        ctx_->currentCell = {static_cast<short>(x), static_cast<short>(y), static_cast<short>(cell->height)};
        BlitSHPTransparent(*ctx_, info.screenX - 30 + block->extraX, info.screenY + block->extraY,
                           *block->extraImage, TileSetPalette(tile->tileSet), IsCellHidden(*cell) ? 128 : 255,
                           {}, -10, false, nullptr);
    }
}

void SceneRenderer::Loop2Smudges()
{
    for (const VisibleCell& info : visibleCells_)
    {
        const Cell& cell = *info.cell;
        ctx_->currentCell.x = static_cast<short>(info.x);
        ctx_->currentCell.y = static_cast<short>(info.y);
        ctx_->currentCell.height = static_cast<short>(cell.height);

        if (cell.smudge < 0 || cell.smudge >= static_cast<int>(scene_.map.smudges.size()))
            continue;
        DrawSmudge(info.screenX, info.screenY,
                   scene_.map.smudges[static_cast<size_t>(cell.smudge)].typeId, info);
    }
}

void SceneRenderer::Loop3Shadows()
{
    const bool showShadows = editor_.Bool("ExtConfigs", "InGameDisplay.Shadow", true);
    for (const VisibleCell& info : visibleCells_)
    {
        const Cell& cell = *info.cell;
        ctx_->currentCell.x = static_cast<short>(info.x);
        ctx_->currentCell.y = static_cast<short>(info.y);
        ctx_->currentCell.height = static_cast<short>(cell.height);

        if (cell.structure >= 0 && cell.structure < static_cast<int>(scene_.map.buildings.size()))
        {
            const BuildingRecord& building = scene_.map.buildings[static_cast<size_t>(cell.structure)];
            if (building.x == info.x && building.y == info.y)
                CollectBuildingParts(building, cell);
        }

        if (!showShadows)
            continue;
        for (int infantry : cell.infantry)
            if (infantry >= 0 && infantry < static_cast<int>(scene_.map.infantry.size()))
                DrawInfantry(info.screenX, info.screenY, scene_.map.infantry[infantry], cell, info, true);
        if (cell.unit >= 0 && cell.unit < static_cast<int>(scene_.map.units.size()))
            DrawUnit(info.screenX, info.screenY, scene_.map.units[cell.unit], cell, info, true);
        if (cell.terrain >= 0 && cell.terrain < static_cast<int>(scene_.map.terrains.size()))
            DrawTerrainObject(info.screenX, info.screenY,
                              scene_.map.terrains[static_cast<size_t>(cell.terrain)].typeId, true, info);
        if (cell.overlay != Cell::NoOverlay)
            DrawOverlay(info.x, info.y, cell, info.screenX, info.screenY, true);
    }
    if (!showShadows)
        return;

    for (size_t i = 0; i < shadowMask_.size(); ++i)
    {
        shadowMask_[i] = static_cast<uint8_t>(shadowMask_[i] + shadowMaskBuildingInfantry_[i]);
        shadowMask_[i] = static_cast<uint8_t>(shadowMask_[i] + shadowMaskTerrain_[i]);
        shadowMask_[i] = static_cast<uint8_t>(shadowMask_[i] + shadowMaskOverlay_[i]);
    }
    // RMG_RENDER_SHADOWMASK=1 dumps the composed mask so the shadow layer can be
    // compared per pixel against the reference instead of by sprite rectangles.
    if (std::getenv("RMG_RENDER_SHADOWMASK") != nullptr)
        DumpMaskPgm("maprender_shadowmask.pgm", shadowMask_);
    DrawShadowMask(ctx_->fb, ctx_->boundary, ctx_->window, shadowMask_, shadowHeightMask_,
                   cellHeightMask_, ctx_->preciseDepth);
}

void SceneRenderer::Loop4Objects()
{
    // Paint a water sheet after the complete cliff face, keeping the
    // attached cell as its origin even when the lower rows need redrawing.
    struct Layer { const VisibleCell* anchor = nullptr; const VisibleCell* last = nullptr; };
    std::map<std::tuple<int,int,int>,Layer> falls;
    for (const auto& info : visibleCells_) {
        const int tile = info.cell->IsoTileTypeIndex();
        const auto it = scene_.tileAnimations.find(tile);
        if (it == scene_.tileAnimations.end() || !it->second.waterfall) continue;
        const auto* image = TileAt(tile);
        if (!image || !image->width) continue;
        const int sub = info.cell->tileSubIndex;
        // Editor coordinates transpose the file's TMP row and column.
        auto& layer = falls[{tile,info.x - sub / image->width,info.y - sub % image->width}];
        if (sub == it->second.attachedSubTile) layer.anchor = &info;
        layer.last = &info;
    }
    std::unordered_map<const VisibleCell*,const VisibleCell*> drops;
    for (const auto& [_,layer] : falls) if (layer.anchor) drops.emplace(layer.last,layer.anchor);

    for (const VisibleCell& info : visibleCells_)
    {
        const Cell& cell = *info.cell;
        ctx_->currentCell.x = static_cast<short>(info.x);
        ctx_->currentCell.y = static_cast<short>(info.y);
        ctx_->currentCell.height = static_cast<short>(cell.height);

        // --- redrawn tiles ---
        if (cell.flag.redrawTerrain)
        {
            int tileIndex = cell.IsoTileTypeIndex();
            const TileType* tile = TileAt(tileIndex);
            if (tile != nullptr)
            {
                const int tileSetOri = tile->tileSet;
                int altImage = cell.flag.altIndex;
                if (!tile->altTypes.empty() && altImage > 0)
                {
                    altImage = std::min(altImage, static_cast<int>(tile->altTypes.size()));
                    if (tile->altTypes[static_cast<size_t>(altImage - 1)])
                        tile = tile->altTypes[static_cast<size_t>(altImage - 1)].get();
                }
                const TileBlock* subTile = BlockAt(*tile, cell.tileSubIndex);
                if (subTile != nullptr && subTile->hasValidImage)
                {
                    const int x1 = info.screenX - 60;
                    const int y1 = info.screenY - 30;
                    const Palette* pal = TileSetPalette(tile->tileSet);
                    const int height = cell.height +
                                       (subTile->yMinusExY < 0 ? ((subTile->yMinusExY + 15) / -30) : 0);
                    SetTerrainEmphasis(info);
                    BlitTerrain(*ctx_, x1 + subTile->xMinusExX, y1 + subTile->yMinusExY, *subTile, pal,
                                IsCellHidden(cell) ? 128 : 255, &shadowMask_, &shadowHeightMask_,
                                static_cast<uint8_t>(height), nullptr, tileSetOri, &objectOverlapMask_);
                    if (subTile->extraImage && redrawExtraTileSets_.count(tileSetOri))
                        BlitSHPTransparent(*ctx_, x1 + 30 + subTile->extraX, y1 + 30 + subTile->extraY,
                            *subTile->extraImage, pal, IsCellHidden(cell) ? 128 : 255, {}, -10, false, nullptr);
                }
            }
        }

        if (const auto drop = drops.find(&info); drop != drops.end())
            DrawAttachedTileAnimation(*drop->second);
        else if (const auto it = scene_.tileAnimations.find(cell.IsoTileTypeIndex());
            it != scene_.tileAnimations.end() && !it->second.waterfall)
            DrawAttachedTileAnimation(info);

        // --- smudges under a redrawn tile ---
        if (cell.flag.redrawTerrain && cell.smudge >= 0 &&
            cell.smudge < static_cast<int>(scene_.map.smudges.size()))
        {
            DrawSmudge(info.screenX, info.screenY,
                       scene_.map.smudges[static_cast<size_t>(cell.smudge)].typeId, info);
        }

        // --- overlays ---
        if (const auto* next = scene_.map.At(info.x + 1, info.y + 1))
            if (IsBridgeOverlay(next->overlay))
                DrawOverlay(info.x + 1, info.y + 1, *next, info.screenX,
                            info.screenY + 30 - (next->height - cell.height) * 15, false);
        if (cell.overlay != Cell::NoOverlay && !IsBridgeOverlay(cell.overlay))
            DrawOverlay(info.x, info.y, cell, info.screenX, info.screenY, false);
        ctx_->currentCell = {static_cast<short>(info.x), static_cast<short>(info.y), static_cast<short>(cell.height)};

        // --- terrain objects ---
        if (cell.terrain >= 0 && cell.terrain < static_cast<int>(scene_.map.terrains.size()))
            DrawTerrainObject(info.screenX, info.screenY,
                              scene_.map.terrains[static_cast<size_t>(cell.terrain)].typeId, false, info);

        // --- building diamond strips queued for this cell ---
        const auto partsIt = buildingParts_.find(info.pos);
        if (partsIt != buildingParts_.end())
        {
            for (const PendingBuildingPart& part : partsIt->second)
            {
                if (!part.image)
                    continue;
                const int destY = part.drawY - part.image->fullHeight / 2;
                const int destLeft = part.drawX + 31;    // BlitSHPTransparent_Building's X offset
                const int destTop = destY - 29;          // and its Y offset
                ++buildingStripsBlitted_;
                if (destLeft < crop_.outputW && destLeft + part.image->fullWidth > 0 &&
                    destTop < crop_.outputH && destTop + part.image->fullHeight > 0)
                    ++buildingStripsOnCanvas_;
                SetBlitTag("building", part.id);
                RecordBlit(part.drawX + 31, destY - 29, part.image->fullWidth,
                           part.image->fullHeight);
                BlitSHPTransparent_Building(*ctx_, part.drawX, destY, *part.image, part.palette, 255);
                if (part.hasFire)
                    DrawDamageFires(part, cell);
            }
        }
        ctx_->currentCell.x = static_cast<short>(info.x);
        ctx_->currentCell.y = static_cast<short>(info.y);
        ctx_->currentCell.height = static_cast<short>(cell.height);

        // --- units ---
        if (cell.unit >= 0 && cell.unit < static_cast<int>(scene_.map.units.size()))
            DrawUnit(info.screenX, info.screenY, scene_.map.units[static_cast<size_t>(cell.unit)], cell,
                     info, false);

        // --- aircraft ---
        if (cell.aircraft >= 0 && cell.aircraft < static_cast<int>(scene_.map.aircraft.size()))
            DrawAircraft(info.screenX, info.screenY,
                         scene_.map.aircraft[static_cast<size_t>(cell.aircraft)], cell, info, false);

        // --- infantry, slot 2 down to 0 ---
        for (int i = 2; i >= 0; --i)
        {
            if (cell.infantry[i] >= 0 && cell.infantry[i] < static_cast<int>(scene_.map.infantry.size()))
                DrawInfantry(info.screenX, info.screenY,
                             scene_.map.infantry[static_cast<size_t>(cell.infantry[i])], cell, info, false);
        }
    }
}

void SceneRenderer::DrawAttachedTileAnimation(const VisibleCell& info)
{
    const int tileIndex = info.cell->IsoTileTypeIndex();
    const auto it = scene_.tileAnimations.find(tileIndex);
    if (it == scene_.tileAnimations.end() || it->second.attachedSubTile != info.cell->tileSubIndex)
        return;

    const auto& animation = it->second;
    const auto customPalette = art_.Bool(animation.name, "TheaterPalette", true)
        ? std::string{} : art_.String(animation.name, "CustomPalette", "anim.pal");
    const Palette* palette = customPalette.empty()
        ? TileSetPalette(TileAt(tileIndex)->tileSet) : PaletteByName(customPalette);
    const auto image = LoadShp(animation.name + TheaterFileExtension(theaterLetter_), 0, palette);
    if (!image)
        return;

    const int x = info.screenX - image->fullWidth / 2 + animation.xOffset +
        art_.Int(animation.name, "XDrawOffset");
    const int y = info.screenY - image->fullHeight / 2 + animation.yOffset +
        art_.Int(animation.name, "YDrawOffset") + 15;
    if (!indexDumpId_.empty() && indexDumpId_ == animation.name)
        DumpIndexImage(animation.name, x, y, *image, palette, -10);
    SetBlitTag("tileanim", animation.name);
    const auto cell = ctx_->currentCell;
    ctx_->currentCell.x = static_cast<short>(info.x);
    ctx_->currentCell.y = static_cast<short>(info.y);
    ctx_->currentCell.height = static_cast<short>(info.cell->height +
        (animation.waterfall ? 0 : MapLighting::TunnelTileAnimHeightOffset));
    DrawImage(x, y, image, palette, {}, -10, false, IsCellHidden(*info.cell) ? 128 : 255, nullptr);
    ctx_->currentCell = cell;
}

std::string SceneRenderer::FinalLoopAnimation(std::string animation) const
{
    std::set<std::string> visited;
    while (art_.Int(animation, "LoopCount", 1) >= 0)
    {
        const auto next = art_.String(animation, "Next");
        if (next.empty())
            break;
        if (!visited.insert(next).second)
            return *visited.begin();
        animation = next;
    }
    return animation;
}

void SceneRenderer::LoadDamageFires()
{
    auto& assets = AssetLayer::Get();
    const auto* palette = assets.LoadPalette("anim.pal");
    if (!palette)
        return;
    std::istringstream types(rules_.String("General", "DamageFireTypes"));
    for (std::string type; std::getline(types, type, ',');)
    {
        const auto first = type.find_first_not_of(" \t");
        if (first == std::string::npos)
            continue;
        const auto animation = FinalLoopAnimation(type.substr(first, type.find_last_not_of(" \t") - first + 1));
        const auto artId = art_.String(animation, "Image", animation);
        const auto file = artId + ".shp";
        const int frames = ShpFrameCount(file);
        const int end = std::min(frames, art_.Int(artId, "LoopEnd", frames));
        for (int frame = art_.Int(artId, "LoopStart", 0); frame < end; ++frame)
            if (auto image = assets.LoadShpFrame(file, frame, palette); image && image->Valid())
                damageFireFrames_.push_back(std::move(image));
    }
}

void SceneRenderer::DrawDamageFires(const PendingBuildingPart& part, const Cell& cell)
{
    if (damageFireFrames_.empty())
        return;

    static thread_local std::mt19937 random(std::random_device{}());
    for (size_t i = 0; i < cell.damagedFires.size(); ++i)
    {
        const auto offset = art_.String(part.id, "DamageFireOffset" + std::to_string(i));
        int x, y;
        if (sscanf_s(offset.c_str(), "%d,%d", &x, &y) != 2)
            break;
        int frame = cell.damagedFires[i];
        if (options_.statePath.empty())
            frame = std::uniform_int_distribution<int>(0, static_cast<int>(damageFireFrames_.size()) - 1)(random);
        if (frame < 0 || frame >= static_cast<int>(damageFireFrames_.size()))
            break;
        const auto& fire = damageFireFrames_[frame];
        BlitSHPTransparent(*ctx_, part.anchorX - fire->fullWidth / 2 + x, part.drawY - fire->fullHeight / 2 + y,
                           *fire, nullptr, 255, {}, -100, false, nullptr);
    }
}

void SceneRenderer::DrawAlphaImages()
{
    for (const auto& entry : alphaImages_)
    {
        if (!entry.second)
            continue;
        BlitSHPTransparent_AlphaImage(*ctx_, entry.first.first, entry.first.second, *entry.second);
    }
    alphaImages_.clear();
}

void SceneRenderer::QueueInsignia(const std::string& id, int x, int y, int rank, bool translucent)
{
    const char* rankName = rank >= 200 ? "Elite" : rank >= 100 ? "Veteran" : "Rookie";
    auto file = rules_.String(id, std::string("Insignia.") + rankName);
    int index;
    if (file.empty())
    {
        if (rank < 100)
            return;
        file = "pips";
        index = rank >= 200 ? 15 : 14;
    }
    else
        index = rules_.Int(id, std::string("InsigniaFrame.") + rankName, rules_.Int(id, "InsigniaFrame"));
    const auto* palette = AssetLayer::Get().LoadPalette("palette.pal");
    if (!palette)
        return;
    if (auto image = LoadShp(file + ".shp", index, palette))
    {
        x += 10 - image->fullWidth / 2;
        y += 21 - image->fullHeight / 2;
        insignias_.push_back({std::move(image), x, y, static_cast<uint8_t>(translucent ? 128 : 255)});
    }
}

void SceneRenderer::DrawInsignias()
{
    for (const auto& item : insignias_)
    {
        SetBlitTag("insignia", "");
        DrawImage(item.x, item.y, item.image, item.image->palette, {}, -100, false, item.alpha, nullptr);
    }
    insignias_.clear();
}

// ---------------------------------------------------------------------------
// Image loading
// ---------------------------------------------------------------------------
std::shared_ptr<const IndexedImage> SceneRenderer::LoadShp(const std::string& file, int frame,
                                                           const Palette* palette)
{
    std::string key = file;
    key += '#';
    key += std::to_string(frame);
    key += '#';
    key += std::to_string(reinterpret_cast<uintptr_t>(palette));
    const auto cached = imageCache_.find(key);
    if (cached != imageCache_.end())
        return cached->second;

    std::shared_ptr<IndexedImage> image = AssetLayer::Get().LoadShpFrame(file, frame, palette);
    std::shared_ptr<const IndexedImage> stored;
    if (image && image->Visible())
    {
        stored = image;
    }
    else if (!AssetLayer::Get().HasFile(file))
    {
        // The file really is absent.
        missingImages_.insert(file);
        ++imagesSkipped_;
    }
    else
    {
        // The file exists but this frame slot is empty (LOBRDB*, placeholder
        // frames in infantry SHPs). Nothing to draw, and not a missing asset.
        ++imagesSkipped_;
    }
    imageCache_.emplace(key, stored);
    return stored;
}

std::shared_ptr<const IndexedImage> SceneRenderer::LoadNamedShp(const std::string& fileBase,
                                                                const char* fallbackExtension,
                                                                int frame, const Palette* palette)
{
    std::shared_ptr<const IndexedImage> image = LoadShp(fileBase + ".shp", frame, palette);
    if (!image && fallbackExtension != nullptr)
        image = LoadShp(fileBase + fallbackExtension, frame, palette);
    return image;
}

const Palette* SceneRenderer::BasePalette(const std::string& artId, const std::string& defaultName)
{
    std::string name = art_.String(artId, "Palette", defaultName);
    if (art_.Bool(artId, "TerrainPalette"))
        name = "iso";
    return PaletteByName(name);
}

const Palette* SceneRenderer::PaletteByName(const std::string& name)
{
    const auto cached = paletteCache_.find(name);
    if (cached != paletteCache_.end())
        return cached->second;

    const Palette* palette = AssetLayer::Get().LoadPalette(FullPaletteName(name, theaterLetter_));
    if (palette == nullptr)
        palette = UnitFallbackPalette();
    paletteCache_.emplace(name, palette);
    return palette;
}

void SceneRenderer::DrawImage(int x, int y, const std::shared_ptr<const IndexedImage>& image,
                              const Palette* basePalette, Bgr houseColor, int extraLightType,
                              bool remap, uint8_t alpha, const std::vector<int8_t>* overlapMask)
{
    if (!image)
        return;
    RecordBlit(x, y, image->fullWidth, image->fullHeight);
    const Palette* palette = basePalette != nullptr ? basePalette : image->palette;
    BlitSHPTransparent(*ctx_, x, y, *image, palette, alpha, houseColor, extraLightType, remap,
                       const_cast<std::vector<int8_t>*>(overlapMask));
    ++imagesDrawn_;
}

// RMG_RENDER_OBJECTS=1 diagnostics: one line per DrawImage (painter order) so an
// offline script can attribute every differing pixel to the object that drew it.
void SceneRenderer::SetBlitTag(const char* kind, const std::string& id)
{
    blitKind_ = kind;
    blitId_ = id;
}

// Writes a binary PGM (P5) of an 8-bit coverage mask, window-sized.
void SceneRenderer::DumpMaskPgm(const char* name, const std::vector<uint8_t>& mask) const
{
    if (mask.empty())
        return;
    const int width = crop_.outputW;
    const int height = crop_.outputH;
    if (static_cast<size_t>(width) * static_cast<size_t>(height) > mask.size())
        return;
    const std::wstring path = DiagnosticsPath(std::wstring(name, name + std::strlen(name)).c_str());
    std::FILE* file = nullptr;
    if (::_wfopen_s(&file, path.c_str(), L"wb") != 0 || file == nullptr)
        return;
    std::fprintf(file, "P5\n%d %d\n255\n", width, height);
    std::fwrite(mask.data(), 1, static_cast<size_t>(width) * height, file);
    std::fclose(file);
}

// RMG_RENDER_INDEXDUMP=<artId>: for the first few terrain objects of that art,
// write the raw palette indices plus the lit palette they were drawn with, so an
// offline script can solve "which index would produce the reference colour".
void SceneRenderer::DumpIndexImage(const std::string& artId, int drawX, int drawY,
                                   const IndexedImage& image, const Palette* litPalette,
                                   int extraLightType)
{
    if (indexDumpCount_ >= 8)
        return;
    const std::wstring stem = DiagnosticsPath(L"maprender_index");
    const std::wstring pgmPath =
        stem + L"_" + std::to_wstring(indexDumpCount_) + L".pgm";
    std::FILE* pgm = nullptr;
    if (::_wfopen_s(&pgm, pgmPath.c_str(), L"wb") != 0 || pgm == nullptr)
        return;
    std::fprintf(pgm, "P5\n%d %d\n255\n", static_cast<int>(image.fullWidth),
                 static_cast<int>(image.fullHeight));
    std::fwrite(image.pixels.data(), 1, image.pixels.size(), pgm);
    std::fclose(pgm);

    const std::wstring textPath = DiagnosticsPath(L"maprender_index.txt");
    std::FILE* text = nullptr;
    if (::_wfopen_s(&text, textPath.c_str(), indexDumpCount_ == 0 ? L"wb" : L"ab") != 0 ||
        text == nullptr)
        return;
    std::fprintf(text, "obj\t%s\t%d\t%d\t%d\t%d\t%d\t%d\n", artId.c_str(), drawX, drawY,
                 static_cast<int>(image.fullWidth), static_cast<int>(image.fullHeight),
                 extraLightType, indexDumpCount_);
    if (litPalette != nullptr && indexDumpCount_ == 0)
    {
        for (int i = 0; i < 256; ++i)
            std::fprintf(text, "pal\t%d\t%d\t%d\t%d\n", i, litPalette->Data[i].R,
                         litPalette->Data[i].G, litPalette->Data[i].B);
    }
    std::fclose(text);
    ++indexDumpCount_;
}

void SceneRenderer::RecordShadow(int x, int y, int width, int height)
{
    if (!recordObjects_)
        return;
    BlitRecord record;
    record.kind = "shadow";
    record.id = blitId_;
    record.x = x;
    record.y = y;
    record.width = width;
    record.height = height;
    shadowRecords_.push_back(std::move(record));
}

void SceneRenderer::RecordBlit(int x, int y, int width, int height)
{
    if (!recordObjects_)
        return;
    BlitRecord record;
    record.kind = blitKind_ != nullptr ? blitKind_ : "?";
    record.id = blitId_;
    record.x = x;
    record.y = y;
    record.width = width;
    record.height = height;
    blitRecords_.push_back(std::move(record));
}

void SceneRenderer::QueueAlphaImage(int x, int y, const std::shared_ptr<const IndexedImage>& image)
{
    if (!image)
        return;
    alphaImages_.emplace_back(std::make_pair(x, y), image);
}

// ---------------------------------------------------------------------------
// Smudges
// ---------------------------------------------------------------------------
void SceneRenderer::DrawSmudge(int x, int y, const std::string& id, const VisibleCell& info)
{
    if (ignoredObjects_.count(id))
        return;
    const std::string artId = ImageIdOf(rules_, id);
    const std::string imageId = ImageIdOf(art_, artId);
    const Palette* palette = PaletteByName(art_.String(artId, "Palette", "iso"));
    std::shared_ptr<const IndexedImage> image = LoadObjectShp(imageId, 0, palette, false);
    if (!image)
    {
        ++imagesSkipped_;
        return;
    }
    SetBlitTag("smudge", id);
    DrawImage(x - image->fullWidth / 2, y - image->fullHeight / 2, image, palette, Bgr{}, -1, false, 255,
              info.aroundRedrawCell ? &objectOverlapMask_ : nullptr);
}

// ---------------------------------------------------------------------------
// Terrain objects
// ---------------------------------------------------------------------------
void SceneRenderer::DrawTerrainObject(int x, int y, const std::string& id, bool shadow,
                                      const VisibleCell& info)
{
    if (ignoredObjects_.count(id))
        return;
    const int rampType = RampType(scene_.tiles, info.cell->IsoTileTypeIndex(), info.cell->tileSubIndex);
    y += GetRampYOffset(rampType);
    SetBlitTag("terrain", id);   // also tags the shadow record below

    const std::string artId = ImageIdOf(rules_, id);
    const std::string imageId = ImageIdOf(art_, artId);
    const bool customPalette = art_.Get(artId, "Palette") != nullptr;
    const bool tiberiumTree = rules_.Bool(id, "SpawnsTiberium");
    const int extraLightType = tiberiumTree ? 6 : (customPalette ? 5 : -1);
    const Palette* palette = PaletteByName(art_.String(artId, "Palette", tiberiumTree ? "unitsno.pal" : "iso"));

    if (shadow)
    {
        // Shadow frame, same dest position as the body (MaskShadowPixels adds
        // the blitter's own offsets).
        const std::string file = ResolveObjectShpFile(imageId, false);
        if (const std::shared_ptr<const IndexedImage> shadowImage = LoadShadowFrame(file, 0, palette))
        {
            ++shadowMaskedTerrain_;
            MaskObjectShadow(x - shadowImage->fullWidth / 2,
                             y - shadowImage->fullHeight / 2 + (tiberiumTree ? -1 : 15), *shadowImage,
                             info.cell->height, shadowMaskTerrain_);
        }
        else
        {
            ++shadowSkippedNoImage_;
        }
        return;
    }

    std::shared_ptr<const IndexedImage> image = LoadObjectShp(imageId, 0, palette, false);
    if (!image)
    {
        ++terrainSkipped_;
        if (debugObjectLines_ < 60)
        {
            DebugLog("[draw] terrain %-12s art=%-12s image=%s: no image\n", id.c_str(), artId.c_str(),
                     imageId.c_str());
            ++debugObjectLines_;
        }
        return;
    }
    const int drawYOffset = tiberiumTree ? -1 : 15;
    // GetObjectPalette uses the *cell's* height for the Level term; leaving a
    // stale currentCell here darkens every terrain object by Level * height.
    ctx_->currentCell.x = static_cast<short>(info.x);
    ctx_->currentCell.y = static_cast<short>(info.y);
    ctx_->currentCell.height = static_cast<short>(info.cell->height);
    if (!indexDumpId_.empty() && indexDumpId_ == artId)
    {
        const CellLocation dumpLocation{ static_cast<short>(info.x), static_cast<short>(info.y),
                                         static_cast<short>(info.cell->height) };
        const Palette* litForDump = palettes_->GetObjectPalette(
            palette, Bgr{}, false, dumpLocation, false, extraLightType);
        DumpIndexImage(artId, x - image->fullWidth / 2, y - image->fullHeight / 2 + drawYOffset,
                       *image, litForDump, extraLightType);
    }
    SetBlitTag("terrain", id);
    DrawImage(x - image->fullWidth / 2, y - image->fullHeight / 2 + drawYOffset, image, palette, Bgr{},
              extraLightType, false, 255,
              info.aroundRedrawCell ? &objectOverlapMask_ : nullptr);
    ++terrainDrawn_;
    if (debugObjectLines_ < 60)
    {
        DebugLog("[draw] terrain %-12s art=%-12s file=%s %dx%d draw=(%d,%d) cell=(%d,%d)\n", id.c_str(),
                 artId.c_str(), imageId.c_str(), image->fullWidth, image->fullHeight,
                 x - image->fullWidth / 2, y - image->fullHeight / 2 + drawYOffset, info.x, info.y);
        ++debugObjectLines_;
    }

    if (editor_.Bool("ExtConfigs", "InGameDisplay.AlphaImage", true))
    {
        const auto file = rules_.String(id, "AlphaImage");
        if (!file.empty())
            if (const auto alpha = LoadShp(file + ".shp", 0, PaletteByName("iso")))
                QueueAlphaImage(x - alpha->fullWidth / 2,
                    y - alpha->fullHeight / 2 + (tiberiumTree ? 0 : 12), alpha);
    }
}

// ---------------------------------------------------------------------------
// Object image naming (CLoadingExt file lookup)
// ---------------------------------------------------------------------------
// The scene names art either by a theatre *extension* (terrain / smudge /
// overlay: "{ImageID}.urb") or by a NewTheater *letter* (buildings, vehicles:
// "GAPOWR" -> "GUPOWR"). FA2sp tries the extension form first for the objects
// that use it and falls back through the letter forms; this does both in the
// order the editor does, so one helper serves every object kind.
std::shared_ptr<const IndexedImage> SceneRenderer::LoadObjectShp(const std::string& imageId, int frame,
                                                                const Palette* palette,
                                                                bool allowLetterSwap)
{
    return LoadObjectImage(imageId, frame, palette, allowLetterSwap, nullptr, nullptr);
}

// The file a scene object's art resolves to (CLoadingExt: theatre extension,
// then .shp, then the NewTheater letter variants, then the plain name).
//
// `letterFirst` mirrors the two different lookups in the editor:
//   * buildings / vehicles / aircraft: GetBuildingFileID starts with the
//     NewTheater letter ("CALA14" -> "CULA14.urb"/"CULA14.SHP") and only falls
//     back to the generic letter and the plain name;
//   * terrain / smudge / overlays: LoadTerrainOrSmudge starts with the theatre
//     extension ("LT_GEN01.urb") and only then tries ".shp".
// The order matters: a plain name that also exists is usually the *other*
// theatre's art, which renders with wrong palette indices.
std::string SceneRenderer::ResolveObjectShpFile(const std::string& imageId, bool allowLetterSwap,
                                                bool letterFirst)
{
    if (imageId.empty())
        return std::string();
    AssetLayer& assets = AssetLayer::Get();
    const char* extension = TheaterFileExtension(theaterLetter_);

    const auto probe = [&](const std::string& base, std::string& out) -> bool {
        if (base.empty())
            return false;
        const std::string withExtension = base + extension;
        if (assets.HasFile(withExtension))
        {
            out = withExtension;
            return true;
        }
        const std::string withShp = base + ".shp";
        if (assets.HasFile(withShp))
        {
            out = withShp;
            return true;
        }
        if (assets.HasFile(base))
        {
            out = base;
            return true;
        }
        return false;
    };

    std::string file;
    const std::string swapped = allowLetterSwap ? SetTheaterLetter(imageId, theaterLetter_, false)
                                                : std::string();
    const std::string generic = allowLetterSwap ? SetTheaterLetter(imageId, theaterLetter_, true)
                                                : std::string();
    // RMG_RENDER_PLAINFIRST=1 flips the order for A/B measurement only.
    static const bool plainFirst = std::getenv("RMG_RENDER_PLAINFIRST") != nullptr;
    if (letterFirst && !plainFirst)
    {
        if (swapped != imageId && probe(swapped, file))
            return file;
        if (generic != imageId && generic != swapped && probe(generic, file))
            return file;
        if (probe(imageId, file))
            return file;
        return std::string();
    }

    if (probe(imageId, file))
        return file;
    if (swapped != imageId && probe(swapped, file))
        return file;
    if (generic != imageId && generic != swapped && probe(generic, file))
        return file;
    return std::string();
}

// SHP frame count from the 8-byte header (Type, Width, Height, FrameCount).
// FA2sp gets this from CShpFile::GetSHPHeader right after CmMixFile::LoadSHP;
// the shared model does not expose it yet, so the file is read directly through
// the asset layer (the result is cached per name).
int SceneRenderer::ShpFrameCount(const std::string& file)
{
    if (file.empty())
        return 0;
    const auto cached = frameCountCache_.find(file);
    if (cached != frameCountCache_.end())
        return cached->second;

    std::vector<uint8_t> bytes;
    int count = 0;
    if (AssetLayer::Get().ReadFile(file, bytes) && bytes.size() >= 8)
        count = static_cast<int>(bytes[6]) | (static_cast<int>(bytes[7]) << 8);
    frameCountCache_.emplace(file, count);
    return count;
}

// Resolve + clamp + load. The clamp mirrors CLoadingExt's
// "if (header.FrameCount / 2 <= nFrame) nFrame = 0;": the first half of a SHP is
// the body art, the second half is the shadow art, so a frame at or past the
// half point is never a valid body frame.
std::shared_ptr<const IndexedImage> SceneRenderer::LoadObjectImage(const std::string& imageId, int frame,
                                                                  const Palette* palette,
                                                                  bool allowLetterSwap,
                                                                  std::string* resolvedFile,
                                                                  int* frameUsed, bool letterFirst)
{
    const std::string file = ResolveObjectShpFile(imageId, allowLetterSwap, letterFirst);
    if (resolvedFile != nullptr)
        *resolvedFile = file;
    if (file.empty())
    {
        ++imagesSkipped_;
        return nullptr;
    }

    const int frameCount = ShpFrameCount(file);
    int used = frame;
    const int bodyFrames = frameCount / 2;
    if (used < 0 || (bodyFrames > 0 && used >= bodyFrames))
        used = 0;
    if (frameUsed != nullptr)
        *frameUsed = used;
    return LoadShp(file, used, palette);
}

// Shadow frame of an already resolved file: frame + FrameCount/2, which is the
// convention CLoadingExt uses for buildings, terrain, smudges and overlays.
std::shared_ptr<const IndexedImage> SceneRenderer::LoadShadowFrame(const std::string& file, int frame,
                                                                 const Palette* palette)
{
    if (file.empty())
        return nullptr;
    const int frames = ShpFrameCount(file);
    if (frames <= 1)
        return nullptr;
    const int shadowFrame = frame + frames / 2;
    if (shadowFrame >= frames)
        return nullptr;
    return LoadShp(file, shadowFrame, palette);
}

void SceneRenderer::MaskObjectShadow(int drawX, int drawY, const IndexedImage& image, int cellHeight,
                                     std::vector<uint8_t>& mask)
{
    // MaskShadowPixels applies the same (+31,-29) destination shift the object
    // blitters do, so the caller passes the body's draw position unchanged.
    RecordShadow(drawX + 31, drawY - 29, image.fullWidth, image.fullHeight);
    MaskShadowPixels(ctx_->window, drawX, drawY, image, mask, shadowHeightMask_,
                     static_cast<uint8_t>(cellHeight), ctx_->preciseDepth);
}

// VoxelDrawer::GetImageData followed by the fixed VXL_Add canvas.
std::shared_ptr<const IndexedImage> SceneRenderer::RenderVoxel(
    const std::string& imageId, int facing, int facings, bool shadow, bool mainBody, int fireAngle, int tilt)
{
    VoxelApi& api = VoxelDll();
    if (!api.ready)
    {
        if (debugLog_ != nullptr)
        {
            static bool warned = false;
            if (!warned)
            {
                warned = true;
                DebugLog("[draw] voxel: CncVxlRenderText.dll not available\n");
            }
        }
        ++imagesSkipped_;
        return nullptr;
    }

    if (!voxelVplLoaded_)
    {
        voxelVplLoaded_ = true;
        std::vector<uint8_t> bytes;
        if (AssetLayer::Get().ReadFile("voxels.vpl", bytes) && !bytes.empty())
        {
            api.create();
            api.setMaxFacing(32);
            float x = 0.05f, y = 1.0f, z = 0.2f;
            const auto light = editor_.String("ExtConfigs", "LightingSource", "0.05,1,0.2");
            sscanf_s(light.c_str(), "%f,%f,%f", &x, &y, &z);
            api.setLightingSource(x, y, z);
            api.loadVpl(bytes.data());
        }
    }

    const unsigned int index = static_cast<unsigned int>(facing * (32 / facings));
    const bool vanillaShadow = mainBody && !editor_.Bool("ExtConfigs", "InGameDisplay.Shadow.OnGround");
    const std::string key = imageId + "#" + std::to_string(index) + "#" + std::to_string(fireAngle) +
        (shadow ? "#s" : "#b") + (vanillaShadow ? "#v" : "#g") + std::to_string(tilt);
    const auto cached = voxelCache_.find(key);
    if (cached != voxelCache_.end())
        return cached->second;

    constexpr int kCanvas = 256;   // VXL_GetAndClear's 0x100 x 0x100 plane

    std::vector<uint8_t> vxlBytes;
    std::vector<uint8_t> hvaBytes;
    if (!AssetLayer::Get().ReadFile(imageId + ".vxl", vxlBytes) ||
        !AssetLayer::Get().ReadFile(imageId + ".hva", hvaBytes) || vxlBytes.empty())
    {
        missingImages_.insert(imageId + ".vxl");
        ++imagesSkipped_;
        voxelCache_.emplace(key, nullptr);
        return nullptr;
    }

    if (api.isVxlLoaded != nullptr && api.isVxlLoaded())
        api.clearVxl();
    if (!api.loadVxl(vxlBytes.data()) || !api.loadHva(hvaBytes.data()))
    {
        ++imagesSkipped_;
        voxelCache_.emplace(key, nullptr);
        return nullptr;
    }

    const auto [angle, direction] = VoxelTiltAngles(tilt);
    if (!api.prepare(index, 0, 0, 0, fireAngle, vanillaShadow, angle, direction))
    {
        voxelCache_.emplace(key, nullptr);
        return nullptr;
    }

    int width = 0;
    int height = 0;
    int offsetX = 0;
    int offsetY = 0;
    if (shadow)
        api.getShadowFrame(index, &width, &height, &offsetX, &offsetY);
    else
        api.getImageFrame(index, &width, &height, &offsetX, &offsetY);
    if (width <= 0 || height <= 0)
    {
        ++imagesSkipped_;
        voxelCache_.emplace(key, nullptr);
        return nullptr;
    }

    unsigned char* buffer = nullptr;
    const bool ok = shadow ? (api.getShadowData != nullptr &&
                              api.getShadowData(index, &buffer))
                           : api.getImageData(index, &buffer);
    if (!ok || buffer == nullptr)
    {
        ++imagesSkipped_;
        voxelCache_.emplace(key, nullptr);
        return nullptr;
    }

    auto image = std::make_shared<IndexedImage>();
    image->fullWidth = static_cast<int16_t>(kCanvas);
    image->fullHeight = static_cast<int16_t>(kCanvas);
    image->pixels.assign(static_cast<size_t>(kCanvas) * kCanvas, 0);
    for (int row = 0; row < height; ++row)
    {
        const int dy = offsetY + row;
        if (dy < 0 || dy >= kCanvas)
            continue;
        for (int col = 0; col < width; ++col)
        {
            const int dx = offsetX + col;
            if (dx < 0 || dx >= kCanvas)
                continue;
            image->pixels[static_cast<size_t>(dy) * kCanvas + dx] = buffer[row * width + col];
        }
    }
    api.free(buffer);
    RebuildRanges(*image);

    if (debugLog_ != nullptr && debugObjectLines_ < 64)
    {
        int nonZero = 0;
        for (uint8_t pixel : image->pixels)
            if (pixel != 0)
                ++nonZero;
        DebugLog("[draw] voxel %-10s facing=%d actFacing=%d index=%u %dx%d+%d+%d nz=%d shadow=%d vanilla=%d\n",
                 imageId.c_str(), facing, facings, index, width, height, offsetX, offsetY, nonZero,
                 shadow ? 1 : 0);
        ++debugObjectLines_;
    }

    voxelCache_.emplace(key, image);
    return image;
}

// ---------------------------------------------------------------------------
// Buildings
// ---------------------------------------------------------------------------
std::pair<IndexedImage, IndexedImage> SceneRenderer::LoadBuildingLayers(
    const std::string& id, const std::string& artId, int status,
    const std::string& file, int frame, int facing, int facings, const Palette* basePalette)
{
    std::vector<ShapeLayer> layers, shadows;
    auto& assets = AssetLayer::Get();
    const Palette* mixed = nullptr;
    const bool hasShadow = editor_.Bool("ExtConfigs", "InGameDisplay.Shadow", true) &&
                           !rules_.Bool(id, "NoShadow") && art_.Bool(artId, "Shadow", true);
    const auto addLayer = [&](const std::string& name, int index, int x, int y, int zAdjust,
                              bool main, bool shadow, uint8_t opacity, const Palette* custom) {
        const int count = ShpFrameCount(name);
        if (!count)
            return;
        if (index < 0 || index >= count)
            index = 0;
        if (auto image = assets.LoadShpFrame(name, index, custom ? custom : basePalette); image && image->Valid())
        {
            layers.push_back({*image, x, y, zAdjust, main, opacity, !custom});
            auto& latest = layers.back().image;
            if (custom && !mixed && basePalette)
            {
                auto palette = MixAnimationPalette(*basePalette, *custom);
                mixed = palette.get();
                animationPalettes_.push_back(std::move(palette));
                for (size_t i = 0; i + 1 < layers.size(); ++i)
                    RemapAnimationPalette(layers[i].image, *basePalette, *mixed, true);
                RemapAnimationPalette(latest, *custom, *mixed, false);
            }
            else if (mixed)
                RemapAnimationPalette(latest, custom ? *custom : *basePalette, *mixed, true);
        }
        if (shadow && hasShadow)
            if (auto image = assets.LoadShpFrame(name, index + count / 2, basePalette); image && image->Valid())
                shadows.push_back({*image, x, y});
    };
    const auto addAnimation = [&](const std::string& animation, int index, int x, int y, int zAdjust,
                                   bool shadow, bool bib, const Palette* custom) {
        const auto stem = ImageIdOf(art_, animation);
        const auto location = Upper(assets.Locate(stem + ".shp").source);
        const bool newTheater = bib || art_.Bool(stem, "NewTheater", art_.Bool(animation, "NewTheater")) ||
            location.find("RA2MD.MIX") != std::string::npos || location.find("RA2.MIX") != std::string::npos;
        const auto name = ResolveObjectShpFile(stem, newTheater, newTheater);
        const int opacity = std::clamp(255 - art_.Int(animation, "Translucency") * 256 / 100, 0, 255);
        addLayer(name, index, x, y, zAdjust, false, shadow, static_cast<uint8_t>(opacity), custom);
    };

    const auto bib = art_.String(artId, "BibShape");
    if (status != kGbinRubble && !bib.empty())
        addAnimation(bib, status == kGbinDamaged ? 1 : 0, 0, 0, 1000000000, true, true, nullptr);

    const int count = ShpFrameCount(file);
    const bool powerUp = !rules_.String(id, "PowersUpBuilding").empty();
    if (frame >= (powerUp ? count : count / 2))
        frame = 0;
    addLayer(file, frame, 0, 0, 0, true, true, 255, nullptr);

    if (status != kGbinRubble)
    {
        static constexpr std::pair<const char*, const char*> keys[] = {
            {"IdleAnim", "IgnoreIdleAnim"}, {"ActiveAnim", "IgnoreActiveAnim1"},
            {"ActiveAnimTwo", "IgnoreActiveAnim2"}, {"ActiveAnimThree", "IgnoreActiveAnim3"},
            {"ActiveAnimFour", "IgnoreActiveAnim4"}, {"SuperAnim", "IgnoreSuperAnim1"},
            {"SuperAnimTwo", "IgnoreSuperAnim2"}, {"SuperAnimThree", "IgnoreSuperAnim3"},
            {"SuperAnimFour", "IgnoreSuperAnim4"},
        };
        for (const auto& [baseKey, ignoreSection] : keys)
        {
            if (editor_.Bool(ignoreSection, id))
                continue;
            const std::string key(baseKey);
            auto anim = art_.String(artId, key);
            if (status == kGbinDamaged)
                anim = art_.String(artId, key + "Damaged", anim);
            if (status == kGbinGarrisonDamaged)
                anim = art_.String(artId, key + "Damaged");
            if (anim.empty())
                continue;
            anim = FinalLoopAnimation(std::move(anim));
            int x = art_.Int(anim, "XDrawOffset"), y = art_.Int(anim, "YDrawOffset");
            if (key == "IdleAnim" || key.find("ActiveAnim") != std::string::npos)
            {
                x += art_.Int(artId, key + "X");
                y += art_.Int(artId, key + "Y");
            }
            const Palette* custom = nullptr;
            if (!art_.Bool(anim, "ShouldUseCellDrawer", true))
                custom = assets.LoadPalette(FullPaletteName(art_.String(anim, "CustomPalette", "anim.pal"), theaterLetter_));
            addAnimation(anim, art_.Int(anim, "LoopStart"), x, y, art_.Int(artId, key + "ZAdjust"),
                         art_.Bool(anim, "Shadow"), false, custom);
        }
    }

    const bool adjustAnimations = editor_.Bool("ExtConfigs", "InGameDisplay.AnimAdjust", true);
    const Palette* palette = mixed ? mixed : basePalette;
    auto body = UnionShapeLayers(layers, palette, adjustAnimations, false);
    auto shadow = UnionShapeLayers(shadows, basePalette, false, true);
    if (status == kGbinRubble || !(rules_.Bool(id, "TurretAnimIsVoxel") || rules_.Bool(id, "Turret")))
        return {std::move(body), std::move(shadow)};

    const bool damaged = status == kGbinDamaged;
    const auto turretKey = damaged && rules_.Get(id, "TurretAnimDamaged") ? "TurretAnimDamaged" : "TurretAnim";
    const auto name = rules_.String(id, turretKey, id + "TUR");
    const int x = rules_.Int(id, "TurretAnimX");
    const int y = rules_.Int(id, "TurretAnimY");
    const int voxelFacing = (facings + 5 * facings / 8 - facing) % facings;
    const int front = (facings + 7 * facings / 8 - facing) % facings;
    const bool barrelInFront = front >= facings / 8 && front < 5 * facings / 8;
    const int fireAngle = rules_.Int(id, "FireAngle", 10);
    layers.clear();
    shadows.clear();
    if (body.Valid())
        layers.push_back({std::move(body)});
    if (shadow.Valid())
        shadows.push_back({std::move(shadow)});

    if (rules_.Bool(id, "TurretAnimIsVoxel"))
    {
        auto barrelName = Upper(name);
        if (barrelName.size() >= 3 && barrelName.compare(barrelName.size() - 3, 3, "TUR") == 0)
            barrelName.replace(barrelName.size() - 3, 3, "BARL");
        else
            barrelName = id + "BARL";
        const auto barrel = RenderVoxel(barrelName, voxelFacing, facings, false, true, fireAngle);
        const int turretAngle = barrel || Upper(name).find("TUR") != std::string::npos ? 0 : fireAngle;
        if (const auto turret = RenderVoxel(name, voxelFacing, facings, false, true, turretAngle))
        {
            IndexedImage combined;
            combined.fullWidth = combined.fullHeight = 256;
            combined.pixels.assign(256 * 256, 0);
            const auto offsetKey = std::to_string((15 - facing * 8 / facings) % 8);
            const auto add = [&](const auto& part, const char* section) {
                AddVoxelPart(combined, part, editor_.Int(section, id + "X" + offsetKey),
                    editor_.Int(section, id + "Y" + offsetKey));
            };
            if (barrelInFront)
                add(turret, "BuildingVoxelTurretsRA2");
            add(barrel, "BuildingVoxelBarrelsRA2");
            if (!barrelInFront)
                add(turret, "BuildingVoxelTurretsRA2");
            combined.Rebuild();
            layers.push_back({std::move(combined), x, y});
        }
    }
    else
    {
        const auto barrel = rules_.Bool(id, "BarrelAnimIsVoxel")
            ? RenderVoxel(rules_.String(id, "VoxelBarrelFile"), voxelFacing, facings, false, true, fireAngle) : nullptr;
        if (barrel && !barrelInFront)
            layers.push_back({*barrel, x, y});
        const int artFacings = art_.Int(name, "Facings", 32);
        const int idle = rules_.Int(id, "TurretAnim.IdleFrames", 1);
        const int index = art_.Int(name, "LoopStart") + facing * artFacings / facings * idle;
        addAnimation(name, index, x, y, 0, art_.Bool(name, "Shadow", true), false, nullptr);
        if (barrel && barrelInFront)
            layers.push_back({*barrel, x, y});
    }
    return {UnionShapeLayers(layers, palette, false, false), UnionShapeLayers(shadows, basePalette, false, true)};
}

void SceneRenderer::CollectBuildingParts(const BuildingRecord& building, const Cell& cell)
{
    const std::string id = building.typeId;
    if (ignoredObjects_.count(id))
    {
        ++buildingsSkipped_;
        return;
    }

    const std::string artId = ImageIdOf(rules_, id);
    const bool turret = rules_.Bool(id, "Turret") || rules_.Bool(id, "TurretAnimIsVoxel");
    const int facingCount = turret ? (editor_.Bool("ExtConfigs", "ExtFacings") ? 32 : 8) : 1;
    const auto foundation = ReadFoundation(art_, id, artId);
    const int rampType = RampType(scene_.tiles, cell.IsoTileTypeIndex(), cell.tileSubIndex);
    const int x1 = ScreenX(building.x, building.y, scene_.map.wph) - crop_.drawOffsetX;
    int y1 = 15 * (building.x + building.y) - 15 * cell.height - crop_.drawOffsetY;
    y1 += GetRampYOffset(rampType);
    if (building.poweredOn && editor_.Bool("ExtConfigs", "InGameDisplay.AlphaImage", true))
    {
        const auto alphaName = rules_.String(id, "AlphaImage");
        if (!alphaName.empty())
        {
            const auto alphaFile = alphaName + ".shp";
            const int frames = ShpFrameCount(alphaFile);
            int alphaFacings = 1;
            while (alphaFacings < 256 && alphaFacings * 2 <= frames)
                alphaFacings *= 2;
            const int facing = static_cast<uint8_t>(building.facing) * facingCount / 256;
            const int index = facing * alphaFacings / facingCount;
            if (const auto alpha = LoadShp(alphaFile, index, PaletteByName("iso")))
                QueueAlphaImage(x1 - alpha->fullWidth / 2 + (foundation.realWidth - foundation.realHeight) * 15,
                    y1 - alpha->fullHeight / 2 + (foundation.realWidth + foundation.realHeight) * 15 / 2, alpha);
        }
    }

    const auto type = scene_.buildingLighting.find(id);
    const bool hidden = type != scene_.buildingLighting.end() ? type->second.invisibleInGame
                                                             : rules_.Bool(id, "InvisibleInGame");
    if (hidden && !options_.invisibleInGame)
    {
        ++buildingsSkipped_;
        return;
    }

    const bool isTerrainPalette = art_.Bool(artId, "TerrainPalette");
    const bool wall = rules_.Bool(id, "Wall");
    const bool gate = rules_.Bool(id, "Gate");
    const int loopStart = art_.Int(artId, "LoopStart", 0);
    const int techLevel = rules_.Int(id, "TechLevel");
    const bool bunker = rules_.Bool(id, "CanOccupyFire");
    bool preOccupied = false;
    if (rules_.Bool(id, "CanBeOccupied"))
    {
        const auto payload = rules_.String(id, "InitialPayload.Types");
        const auto first = IniFile::Upper(payload.substr(0, payload.find(',')));
        if (!first.empty())
            if (const auto* types = rules_.Entries("InfantryTypes"))
                preOccupied = std::any_of(types->begin(), types->end(), [&first](const auto& entry) {
                    return IniFile::Upper(entry.second) == first;
                });
    }
    int nFacing = 0;
    if (facingCount > 1)
    {
        nFacing = (facingCount + 7 * facingCount / 8 -
                   (building.facing * facingCount / 256) % facingCount) %
                  facingCount;
    }

    // Building state (DrawBuilding's status ladder).
    const int strength = building.strength;
    const int conditionYellow = static_cast<int>((scene_.rules.conditionYellow + 0.001f) * 256);
    const int conditionRed = static_cast<int>((scene_.rules.conditionRed + 0.001f) * 256);
    int status = kGbinNormal;
    if (bunker && techLevel < 0)
    {
        if (strength == 0)
            status = kGbinRubble;
        else if (conditionRed > strength)
            status = kGbinDamaged;
        else if (conditionYellow > strength)
            status = kGbinGarrisonDamaged;
    }
    else
    {
        if (strength == 0)
            status = kGbinRubble;
        else if (conditionYellow > strength)
            status = kGbinDamaged;
    }

    // Frame per state (CLoadingExt::LoadBuilding_Normal/_Damaged/_Rubble).
    const int normalFrame = gate ? 0 : loopStart + (preOccupied ? 2 : 0);
    int frame = normalFrame;
    std::string paletteName = art_.String(artId, "Palette", isTerrainPalette ? "iso" : "unit");
    switch (status)
    {
    case kGbinDamaged:
        frame = gate ? art_.Int(artId, "GateStages", 0) + 1
                     : loopStart + 1 + (preOccupied && techLevel > -1 ? 2 : 0) - (wall ? 1 : 0);
        break;
    case kGbinRubble:
        frame = loopStart + 3;
        paletteName = art_.String(artId, "RubblePalette", "iso");
        break;
    default:
        frame = normalFrame;
        break;
    }


    if (frame < 0)
        frame = normalFrame;

    // CLoadingExt::GetBuildingFileID: art Image=, then the theatre letter, then
    // the generic letter, then the plain name.
    const std::string imageId = ImageIdOf(art_, artId);
    const std::string file = ResolveObjectShpFile(imageId, true, true);
    auto [trimmed, trimmedShadow] = LoadBuildingLayers(id, artId, status, file, frame,
        nFacing, facingCount, PaletteByName(paletteName));
    const Palette* basePalette = trimmed.palette;
    if (!trimmed.Valid())
    {
        ++buildingsSkipped_;
        DebugLog("[draw] building %s (%d,%d) status %d frame %d: no image (id %s)\n", id.c_str(),
                 building.x, building.y, status, frame, imageId.c_str());
        return;
    }

    TrimImageEdges(trimmed);

    std::vector<IndexedImage> strips;
    SplitBuildingStrips(trimmed, foundation, strips);

    const Bgr houseColor = ToBgr(building.house);
    // DrawBuilding: GetObjectPalette(clips[0]->pPalette, color,
    // !isTerrain && !isRubble, {X, Y, cellHeight}, false, isRubble || isTerrain ? 4 : 3)
    const bool isRubble = status == kGbinRubble;
    const bool remapColors = !isTerrainPalette && !isRubble;
    const Palette* litPalette = palettes_->GetObjectPalette(
        basePalette, houseColor, remapColors,
        CellLocation{ static_cast<short>(building.x), static_cast<short>(building.y),
                      static_cast<short>(cell.height) },
        false, (isRubble || isTerrainPalette) ? 4 : 3);

    // RMG_RENDER_DUMP=<building id>: index histogram with the raw, remapped and
    // final colours, for palette comparison against the reference render.
    // RMG_RENDER_DUMP_DIR=<dir> additionally writes the trimmed index image as
    // a PGM plus a text line with its destination box.
    {
        static const char* dumpId = std::getenv("RMG_RENDER_DUMP");
        static const char* dumpDir = std::getenv("RMG_RENDER_DUMP_DIR");
        if (dumpDir != nullptr && debugLog_ != nullptr)
        {
            char name[MAX_PATH] = "";
            std::snprintf(name, sizeof(name), "%s\\%s_%d_%d.pgm", dumpDir, id.c_str(), building.x,
                          building.y);
            FILE* pgm = nullptr;
            if (fopen_s(&pgm, name, "wb") == 0 && pgm != nullptr)
            {
                std::fprintf(pgm, "P5\n%d %d\n255\n", trimmed.fullWidth, trimmed.fullHeight);
                std::fwrite(trimmed.pixels.data(), 1, trimmed.pixels.size(), pgm);
                std::fclose(pgm);
                const int boxX = ScreenX(building.x, building.y, scene_.map.wph) - crop_.drawOffsetX -
                                 trimmed.fullWidth / 2 + 31;
                const int boxY = 15 * (building.x + building.y) - 15 * cell.height -
                                 crop_.drawOffsetY - trimmed.fullHeight / 2 - 29;
                std::fprintf(debugLog_, "[pgm] %s frame=%d box=%d,%d,%d,%d palette=%s\n", name, frame,
                             boxX, boxY, trimmed.fullWidth, trimmed.fullHeight, paletteName.c_str());
            }
        }
        if (dumpId != nullptr && id == dumpId && debugLog_ != nullptr)
        {
            int histogram[256] = { 0 };
            for (uint8_t pixel : trimmed.pixels)
                ++histogram[pixel];
            std::fprintf(debugLog_, "[dump] %s house=%06X terrainPal=%d rubble=%d remap=%d light=%d\n",
                         id.c_str(), building.house, isTerrainPalette ? 1 : 0, isRubble ? 1 : 0,
                         remapColors ? 1 : 0, palettes_->LightingEnabled() ? 1 : 0);
            for (int shown = 0; shown < 10; ++shown)
            {
                int best = -1;
                for (int i = 0; i < 256; ++i)
                    if (histogram[i] > 0 && (best < 0 || histogram[i] > histogram[best]))
                        best = i;
                if (best < 0)
                    break;
                const Bgr raw = basePalette->Data[best];
                const Bgr lit = litPalette->Data[best];
                std::fprintf(debugLog_,
                             "[dump]   idx %3d x%-6d raw=(%3d,%3d,%3d) lit=(%3d,%3d,%3d)\n", best,
                             histogram[best], raw.R, raw.G, raw.B, lit.R, lit.G, lit.B);
                histogram[best] = 0;
            }
        }
    }
    QueueInsignia(id, x1, y1 + (foundation.width + foundation.height - 2) * 15 / 2, 0);
    if (trimmedShadow.Visible())
    {
        TrimImageEdges(trimmedShadow);
        MaskObjectShadow(x1 - trimmedShadow.fullWidth / 2, y1 - trimmedShadow.fullHeight / 2,
                         trimmedShadow, cell.height, shadowMaskBuildingInfantry_);
    }

    int nonZero = 0;
    for (uint8_t pixel : trimmed.pixels)
        if (pixel != 0)
            ++nonZero;

    ++buildingsCollected_;
    if (debugObjectLines_ < 60)
    {
        int queued = 0;
        for (const IndexedImage& strip : strips)
            if (strip.fullWidth > 0)
                ++queued;
        const IndexedImage& first = strips.empty() ? trimmed : strips.front();
        DebugLog("[draw] building %-12s (%3d,%3d) f=%3d st=%d frame=%2d loop=%2d/%2d %dx%d nz=%d strips=%2d "
                 "first=%dx%d clip=%d,%d draw=(%d,%d) parts=%d file=%s\n",
                 id.c_str(), building.x, building.y, building.facing, status, frame, loopStart,
                 art_.Int(artId, "LoopEnd", -1), trimmed.fullWidth, trimmed.fullHeight, nonZero,
                 static_cast<int>(strips.size()), first.fullWidth, first.fullHeight,
                 first.clip.fullWidth, first.clip.leftOffset,
                 x1 - first.clip.fullWidth / 2 + first.clip.leftOffset, y1, queued, file.c_str());
        ++debugObjectLines_;
    }

    bool objectsOnFoundation = false;
    for (const auto& [dx, dy] : foundation.occupied)
    {
        if (const auto* occupied = scene_.map.At(building.x + dx, building.y + dy))
            if (occupied->unit >= 0 || occupied->aircraft >= 0 || occupied->infantry[0] >= 0 ||
                occupied->infantry[1] >= 0 || occupied->infantry[2] >= 0)
            {
                objectsOnFoundation = true;
                break;
            }
    }
    for (size_t i = 0; i < strips.size(); ++i)
    {
        const int index = static_cast<int>(i);
        const auto [coordX, coordY] = foundation.bottom[i];
        const int targetX = building.x + coordX;
        const int targetY = building.y + coordY;
        int targetPos = scene_.map.CoordIndex(building.x, building.y);
        if (!objectsOnFoundation && scene_.map.IsCoordInMap(targetX, targetY))
            targetPos = scene_.map.CoordIndex(targetX, targetY);

        PendingBuildingPart part;
        part.image = std::make_shared<IndexedImage>(std::move(strips[i]));
        part.palette = litPalette;
        part.id = artId;
        part.drawX = x1 - part.image->clip.fullWidth / 2 + part.image->clip.leftOffset;
        part.drawY = y1;
        part.anchorX = x1;
        part.hasFire = index == foundation.width - 1 && status == kGbinDamaged &&
                       (!bunker || techLevel < 0 || strength < conditionRed);
        buildingParts_[targetPos].push_back(std::move(part));
        ++buildingStripsQueued_;

    }
}

// ---------------------------------------------------------------------------
// Units
// ---------------------------------------------------------------------------
std::shared_ptr<const IndexedImage> SceneRenderer::LoadVehicleImage(
    const std::string& id, int rawFacing, int rampType, bool shadow, const Palette*& palette)
{
    if (shadow && rules_.Bool(id, "NoShadow"))
        return nullptr;
    const auto artId = ImageIdOf(rules_, id);
    const auto imageId = rules_.Bool("General", "ArtImageSwap") ? ImageIdOf(art_, artId) : artId;
    palette = PaletteByName(art_.String(artId, "Palette", "unit"));
    const bool extended = editor_.Bool("ExtConfigs", "ExtFacings");
    const bool hasTurret = rules_.Bool(id, "Turret");
    if (!art_.Bool(artId, "Voxel"))
    {
        int facings = std::clamp(art_.Int(artId, "Facings", 8), 1, 256);
        facings = facings < 8 ? 1 : (facings + 7) / 8 * 8;
        const int targetFacings = (extended || facings == 1) ? facings : 8;
        const int rotation = editor_.Int("ExtConfigs", "SHPVehicle.FacingOffset", 1) * targetFacings / 8;
        const int initial = static_cast<uint8_t>(rawFacing) * targetFacings / 256;
        const int turned = (initial + rotation % targetFacings + targetFacings) % targetFacings;
        const bool standing = art_.Get(artId, "StandingFrames") != nullptr;
        const int walkFrames = art_.Int(artId, "WalkFrames", 1);
        const int start = art_.Int(artId, standing ? "StartStandFrame" : "StartWalkFrame");
        const int step = standing ? art_.Int(artId, "StandingFrames", 1) : walkFrames;
        const int index = start + (turned * facings / targetFacings) * step;
        const std::string file = imageId + ".shp";
        auto image = shadow ? LoadShadowFrame(file, index, palette) : LoadShp(file, index, palette);
        if (!hasTurret)
            return image;
        const auto separate = imageId + "tur.shp";
        const bool separateTurret = AssetLayer::Get().HasFile(separate);
        const std::string& turretFile = separateTurret ? separate : file;
        const int turretIndex = turned * 32 / targetFacings + (separateTurret ? 0 : facings * walkFrames);
        auto turret = shadow ? LoadShadowFrame(turretFile, turretIndex, palette)
                             : LoadShp(turretFile, turretIndex, palette);
        if (!turret)
            return image;
        std::vector<ShapeLayer> layers;
        if (image)
            layers.push_back({*image});
        layers.push_back({*turret});
        return std::make_shared<const IndexedImage>(UnionShapeLayers(layers, palette, false, shadow));
    }

    const int facings = extended ? 32 : 8;
    const int facing = static_cast<uint8_t>(rawFacing) * facings / 256;
    const int actualFacing = (facing + facings - 2 * facings / 8) % facings;
    const int tilt = editor_.Bool("ExtConfigs", "ExtTilts") ? VoxelTilt(rampType) : 0;
    auto body = RenderVoxel(imageId, actualFacing, facings, shadow, true, 0, tilt);
    const bool turretShadow = art_.Bool(artId, "TurretShadow", rules_.Bool("AudioVisual", "DrawTurretShadow"));
    if (!hasTurret || (shadow && !turretShadow))
        return body;

    const std::string key = "vehicle#" + id + "#" + std::to_string(facing) + "#" + std::to_string(tilt) +
        (shadow ? "#s" : "#b");
    auto [entry, inserted] = voxelCache_.try_emplace(key, nullptr);
    if (!inserted)
        return entry->second;
    auto& cached = entry->second;
    const int fireAngle = rules_.Int(id, "FireAngle", 10);
    auto turret = RenderVoxel(imageId + "tur", actualFacing, facings, shadow, !shadow, 0, tilt);
    auto barrel = RenderVoxel(imageId + "barl", actualFacing, facings, shadow, !shadow, fireAngle, tilt);
    if (!turret && !barrel)
        return cached = body;

    auto combined = std::make_shared<IndexedImage>();
    if (body)
        *combined = *body;
    else
    {
        combined->fullWidth = combined->fullHeight = 256;
        combined->pixels.assign(256 * 256, 0);
    }
    const auto suffix = std::to_string(facing);
    const int turretX = editor_.Int("VehicleVoxelTurretsRA2", id + "X" + suffix);
    const int turretY = editor_.Int("VehicleVoxelTurretsRA2", id + "Y" + suffix);
    const int barrelX = editor_.Int("VehicleVoxelBarrelsRA2", id + "X" + suffix);
    const int barrelY = editor_.Int("VehicleVoxelBarrelsRA2", id + "Y" + suffix);
    const bool barrelInFront = art_.Bool(artId, "BarrelOverTurret") ||
        (facing >= facings / 8 && facing < 5 * facings / 8);
    const int turretCount = 1 + std::clamp(art_.Int(artId, "ExtraTurretCount"), 0, 64);
    const int barrelCount = std::clamp(art_.Int(artId, "ExtraBarrelCount"), 0, 64);
    for (int i = 0; i < turretCount; ++i)
    {
        int f = 0, l = 0, h = 0;
        const auto offsetKey = i == 0 ? std::string("TurretOffset") : "ExtraTurretOffset" + std::to_string(i - 1);
        const auto offset = art_.String(artId, offsetKey);
        sscanf_s(offset.c_str(), "%d,%d,%d", &f, &l, &h);
        const auto [tx, ty] = VehicleTurretOffset(f, l, h, actualFacing, facings, tilt);
        if (barrelInFront)
            AddVoxelPart(*combined, turret, tx + turretX, ty + turretY);
        if (barrel)
        {
            for (int j = 0; j <= barrelCount; ++j)
            {
                const auto barrelKey = j == 0 ? std::string("BarrelOffset") : "ExtraBarrelOffset" + std::to_string(j - 1);
                const auto [bx, by] = VehicleTurretOffset(f, l + art_.Int(artId, barrelKey), h,
                    actualFacing, facings, tilt);
                AddVoxelPart(*combined, barrel, bx + barrelX, by + barrelY);
            }
        }
        if (!barrelInFront)
            AddVoxelPart(*combined, turret, tx + turretX, ty + turretY);
    }
    combined->Rebuild();
    cached = combined;
    return combined;
}

void SceneRenderer::DrawUnit(int x, int y, const UnitRecord& unit, const Cell& cell,
                             const VisibleCell& info, bool shadow)
{
    const auto& id = unit.typeId;
    if (ignoredObjects_.count(id))
        return;
    const bool cloakable = rules_.Bool(id, "Cloakable") &&
        (!options_.currentLayers || editor_.Bool("ExtConfigs", "InGameDisplay.Cloakable"));
    if (shadow && cloakable)
        return;
    const int rampType = RampType(scene_.tiles, cell.IsoTileTypeIndex(), cell.tileSubIndex);
    y += GetRampYOffset(rampType);
    const int land = LandType(cell.IsoTileTypeIndex(), cell.tileSubIndex);
    const bool water = editor_.Bool("ExtConfigs", "InGameDisplay.Water", true) &&
        (land == 9 || land == 10) && unit.isAboveGround != "1";
    std::string alternate;
    if (water)
        alternate = rules_.String(id, "WaterImage");
    if (editor_.Bool("ExtConfigs", "InGameDisplay.Damage", true))
    {
        if (unit.health < static_cast<int>((scene_.rules.conditionRed + 0.001f) * 256))
            alternate = rules_.String(id, water ? "WaterImage.ConditionRed" : "Image.ConditionRed");
        else if (unit.health < static_cast<int>((scene_.rules.conditionYellow + 0.001f) * 256))
            alternate = rules_.String(id, water ? "WaterImage.ConditionYellow" : "Image.ConditionYellow");
    }
    if (unit.status == "Unload" && editor_.Bool("ExtConfigs", "InGameDisplay.Deploy", true))
        alternate = rules_.String(id, "UnloadingClass");

    const auto locomotor = rules_.String(id, "Locomotor");
    const bool hover = rules_.String(id, "SpeedType") == "Hover" &&
        (locomotor == "Hover" || locomotor == "{4A582742-9839-11d1-B709-00A024DDAFD1}");
    const Palette* palette = nullptr;
    const auto& type = alternate.empty() ? id : alternate;
    const auto image = LoadVehicleImage(type, unit.facing, !shadow && hover ? 0 : rampType, shadow, palette);
    if (!image)
        return;

    const bool bridge = editor_.Bool("ExtConfigs", "InGameDisplay.Bridge", true) && unit.isAboveGround == "1";
    const int hovering = !shadow && hover && editor_.Bool("ExtConfigs", "InGameDisplay.Hover", true) ? 10 : 0;
    if (!shadow)
        QueueInsignia(id, x, y - (bridge ? 60 : 0) - hovering, unit.veterancy);
    x -= image->fullWidth / 2;
    y += 15 - image->fullHeight / 2 - (bridge ? 60 : 0) - hovering;
    SetBlitTag("unit", type);
    if (shadow)
    {
        static const Palette shadowPalette{};
        DrawImage(x, y, image, &shadowPalette, {}, -200, false, 128, nullptr);
        return;
    }
    DrawImage(x, y, image, palette, ToBgr(unit.house), 0, true, cloakable ? 128 : 255,
              info.aroundRedrawCell ? &objectOverlapMask_ : nullptr);
}

void SceneRenderer::DrawInfantry(int x, int y, const InfantryRecord& infantry, const Cell& cell,
                                 const VisibleCell& info, bool shadow)
{
    const auto& id = infantry.typeId;
    if (ignoredObjects_.count(id))
        return;
    const bool cloakable = rules_.Bool(id, "Cloakable") &&
        (!options_.currentLayers || editor_.Bool("ExtConfigs", "InGameDisplay.Cloakable"));
    if (shadow && cloakable)
        return;
    const int rampType = RampType(scene_.tiles, cell.IsoTileTypeIndex(), cell.tileSubIndex);
    const int nFacing = 7 - (infantry.facing / 32) % 8;

    const std::string artId = ImageIdOf(rules_, id);
    std::string imageId = rules_.Bool("General", "ArtImageSwap") ? ImageIdOf(art_, artId) : artId;
    if (rules_.Bool(id, "AlternateTheaterArt") ||
        (theaterLetter_ == 'A' && rules_.Bool(id, "AlternateArcticArt")))
        imageId += theaterLetter_;
    if (!art_.HasSection(imageId))
        imageId = artId;

    const std::string sequence = art_.String(imageId, "Sequence");
    const int land = LandType(cell.IsoTileTypeIndex(), cell.tileSubIndex);
    const bool swim = editor_.Bool("ExtConfigs", "InGameDisplay.Water", true) &&
        (land == 9 || land == 10) && infantry.isAboveGround != "1" &&
        rules_.String(id, "MovementZone") == "AmphibiousDestroyer" && art_.Get(sequence, "Swim");
    const bool deployed = editor_.Bool("ExtConfigs", "InGameDisplay.Deploy", true) &&
        infantry.status == "Unload" && rules_.Bool(id, "Deployer") && art_.Get(sequence, "Deployed");
    const std::string frames = art_.String(sequence, swim ? "Swim" : deployed ? "Deployed" : "Guard", "0,1,1");
    int frameStart = 0;
    int frameCount = 1;
    int frameStep = 1;
    sscanf_s(frames.c_str(), "%d,%d,%d", &frameStart, &frameCount, &frameStep);
    const int frame = frameStart + nFacing * frameStep;
    if (shadow && !swim && rules_.Bool(id, "NoShadow"))
        return;
    const Palette* palette = PaletteByName(art_.String(artId, "Palette", "unit"));
    const std::string file = imageId + ".shp";
    const auto image = shadow ? LoadShadowFrame(file, frame, palette) : LoadShp(file, frame, palette);
    if (!image)
        return;

    OffsetInfantrySubcell(x, y, infantry.subCell, rampType);
    const bool onBridge = editor_.Bool("ExtConfigs", "InGameDisplay.Bridge", true) &&
        infantry.isAboveGround == "1";
    if (onBridge)
        y -= 60;
    if (!shadow)
        QueueInsignia(id, x - 5, y - 19, infantry.veterancy);
    x -= image->fullWidth / 2;
    y -= image->fullHeight / 2;
    SetBlitTag("infantry", imageId);
    if (shadow)
    {
        MaskObjectShadow(x, y, *image, cell.height, shadowMaskBuildingInfantry_);
        return;
    }
    const short height = ctx_->currentCell.height;
    if (onBridge)
        ctx_->currentCell.height = static_cast<short>(std::min(14, height + 4));
    DrawImage(x, y, image, palette, ToBgr(infantry.house), 1, true, cloakable ? 128 : 255,
              info.aroundRedrawCell ? &objectOverlapMask_ : nullptr);
    ctx_->currentCell.height = height;
}

void SceneRenderer::DrawAircraft(int x, int y, const UnitRecord& aircraft, const Cell& cell,
                                 const VisibleCell& info, bool shadow)
{
    const auto& id = aircraft.typeId;
    if (shadow || ignoredObjects_.count(id))
        return;
    const int rampType = RampType(scene_.tiles, cell.IsoTileTypeIndex(), cell.tileSubIndex);
    y += GetRampYOffset(rampType);
    std::string alternate;
    if (editor_.Bool("ExtConfigs", "InGameDisplay.Damage", true))
    {
        if (aircraft.health < static_cast<int>((scene_.rules.conditionRed + 0.001f) * 256))
            alternate = rules_.String(id, "Image.ConditionRed");
        else if (aircraft.health < static_cast<int>((scene_.rules.conditionYellow + 0.001f) * 256))
            alternate = rules_.String(id, "Image.ConditionYellow");
    }
    const auto& type = alternate.empty() ? id : alternate;
    const Palette* palette = nullptr;
    const auto image = LoadVehicleImage(type, aircraft.facing, rampType, false, palette);
    if (!image)
        return;

    const bool cloakable = rules_.Bool(id, "Cloakable") &&
        (!options_.currentLayers || editor_.Bool("ExtConfigs", "InGameDisplay.Cloakable"));
    QueueInsignia(id, x, y, aircraft.veterancy);
    SetBlitTag("aircraft", type);
    DrawImage(x - image->fullWidth / 2, y - image->fullHeight / 2 + 15, image, palette,
              ToBgr(aircraft.house), 2, true, cloakable ? 128 : 255,
              info.aroundRedrawCell ? &objectOverlapMask_ : nullptr);
}

// ---------------------------------------------------------------------------
// Overlays
// ---------------------------------------------------------------------------
void SceneRenderer::LoadOverlayArt(int index, OverlayInfo& info)
{
    // CLoadingExt::LoadOverlay selects both the file and its palette from
    // the search result. A fallback to another theater also changes the palette.
    info.loaded = true;
    AssetLayer& assets = AssetLayer::Get();
    constexpr std::string_view theaterOrder = "TAUNLD";
    const auto find = [&](const std::string& candidate) {
        if (info.file.empty() && assets.HasFile(candidate))
            info.file = candidate;
    };
    char paletteTheater = theaterLetter_;
    std::string paletteName = "iso";
    find(info.artId + TheaterFileExtension(theaterLetter_));
    if (info.file.empty())
    {
        const std::string plain = info.artId + ".shp";
        paletteName = "unit";
        if (info.artId.size() < 2)
            find(plain);
        else
        {
            const bool ares = editor_.Bool("ExtConfigs", "NewTheaterType", true);
            find(SetTheaterLetter(plain, theaterLetter_, false, ares));
            find(SetTheaterLetter(plain, theaterLetter_, true));
            find(plain);
            if (!editor_.Bool("ExtConfigs", "UseStrictNewTheater"))
            {
                std::string fallback = plain;
                for (char letter : theaterOrder)
                {
                    fallback[1] = letter;
                    find(fallback);
                }
            }
        }
    }
    for (char letter : theaterOrder)
    {
        if (!info.file.empty())
            break;
        find(info.artId + TheaterFileExtension(letter));
        paletteName = "iso";
        paletteTheater = letter;
    }
    if (info.file.empty())
        return;

    const bool orePalette = info.tiberium || info.veins || rules_.Bool(info.id, "IsVeinholeMonster");
    info.palette = assets.LoadPalette(orePalette ? "temperat.pal" : FullPaletteName(paletteName, paletteTheater));
    const auto custom = art_.String(info.id, "Palette");
    if (!custom.empty())
        if (const Palette* palette = assets.LoadPalette(FullPaletteName(custom, theaterLetter_)))
            info.palette = palette;
    if (!info.palette)
        info.palette = UnitFallbackPalette();

    const int hostLimit = std::clamp(editor_.Int("ExtConfigs", "OverlayDataLimit", 60), 1, 256);
    const int ruleLimit = rules_.Int(info.id, "OverlayDisplayLimit", hostLimit);
    const int displayLimit = editor_.Int("OverlayDisplayLimit", std::to_string(index), ruleLimit);
    info.frameCount = ShpFrameCount(info.file);
    info.displayLimit = std::min({info.frameCount, hostLimit, displayLimit});
    if (!info.wall)
    {
        const auto cellAnim = rules_.String(info.id, "CellAnim");
        if (!cellAnim.empty())
            info.cellAnim = ImageIdOf(art_, cellAnim);
    }
    DebugLog("[draw] overlay %-12s file=%s pal=%s frames=%d/%d\n",
             info.id.c_str(), info.file.c_str(), paletteName.c_str(), info.displayLimit, info.frameCount);
}

const OverlayFrame& SceneRenderer::LoadOverlayFrame(int index, int frame, OverlayInfo& info)
{
    auto [entry, inserted] = overlayFrames_.try_emplace(static_cast<uint32_t>(index) * 256u + frame);
    auto& result = entry->second;
    if (!inserted)
        return result;
    if (!info.loaded)
        LoadOverlayArt(index, info);
    auto& assets = AssetLayer::Get();
    if (frame >= info.displayLimit ||
        (frame >= info.frameCount / 2 && !editor_.Bool("Debug", "IgnoreSHPImageHeadUnused") &&
            !assets.IsShpFrameMarked(info.file, frame)))
        return result;

    result.palette = info.palette;
    result.body = LoadShp(info.file, frame, info.palette);
    const bool shadows = editor_.Bool("ExtConfigs", "InGameDisplay.Shadow", true);
    if (shadows && frame < info.frameCount / 2)
        result.shadow = LoadShp(info.file, frame + info.frameCount / 2, info.palette);
    if (info.cellAnim.empty())
        return result;

    const auto& anim = info.cellAnim;
    const std::string animFile = ResolveObjectShpFile(ImageIdOf(art_, anim), art_.Bool(anim, "NewTheater"), true);
    const int count = ShpFrameCount(animFile);
    if (count == 0)
        return result;
    int animFrame = art_.Int(anim, "LoopStart");
    if (animFrame < 0 || animFrame >= count)
        animFrame = 0;
    const auto paletteName = info.tiberium ? std::string("unit") : art_.String(anim, "CustomPalette", "anim.pal");
    if (const Palette* palette = assets.LoadPalette(FullPaletteName(paletteName, theaterLetter_)))
        result.palette = palette;

    const int x = art_.Int(anim, "XDrawOffset");
    const int y = art_.Int(anim, "YDrawOffset") + 60 - GetOverlayDrawOffset(&info, index, frame);
    const auto combine = [&](const std::shared_ptr<const IndexedImage>& shape, int number, bool shadow) {
        std::vector<ShapeLayer> layers;
        if (shape)
        {
            layers.push_back({*shape});
            if (!shadow && result.palette != info.palette)
                RemapAnimationPalette(layers.back().image, *info.palette, *result.palette, false);
        }
        if (auto animation = LoadShp(animFile, number, result.palette))
            layers.push_back({*animation, x, y});
        return std::make_shared<const IndexedImage>(UnionShapeLayers(layers, result.palette, false, shadow));
    };
    result.body = combine(result.body, animFrame, false);
    result.shadow = shadows && art_.Bool(anim, "Shadow")
        ? combine(result.shadow, animFrame + count / 2, true) : nullptr;
    return result;
}

void SceneRenderer::DrawOverlay(int cellX, int cellY, const Cell& cell, int screenX, int screenY, bool shadow)
{
    const int overlay = cell.overlay;
    const int data = cell.overlayData;
    if (overlay >= static_cast<int>(overlays_.size()))
        return;
    auto& info = overlays_[overlay];
    if (info.id.empty() || (!options_.frameMode &&
        (ignoredObjects_.count(info.id) || (!options_.invisibleInGame && (rules_.Bool(info.id, "IsRubble") ||
            overlay == 100 || overlay == 101 || overlay == 231 || overlay == 232)))))
        return;

    OverlayFrame frame;
    if (options_.frameMode)
    {
        if (!info.loaded)
            LoadOverlayArt(overlay, info);
        frame.palette = info.palette;
        if (data < info.frameCount)
            frame.body = LoadShp(info.file, data, frame.palette);
    }
    else
        frame = LoadOverlayFrame(overlay, data, info);
    const auto& shape = shadow ? frame.shadow : frame.body;
    if (!shape || !shape->Visible())
    {
        if (!shadow)
            ++overlaysSkipped_;
        return;
    }
    const int x = screenX - shape->fullWidth / 2;
    const int y = screenY + GetOverlayDrawOffset(&info, overlay, data) - shape->fullHeight / 2;
    SetBlitTag("overlay", info.artId);
    if (shadow)
    {
        MaskObjectShadow(x, y, *shape, cell.height, shadowMaskOverlay_);
        return;
    }
    const bool ore = OreSection(overlay) != nullptr;
    ctx_->currentCell = {static_cast<short>(cellX), static_cast<short>(cellY), static_cast<short>(cell.height)};
    const Palette* palette = palettes_->GetOverlayPalette(frame.palette, ctx_->currentCell, overlay, ore);
    if (ore)
        SetOreEmphasis(cell);
    DrawImage(x, y, shape, palette, Bgr{}, ore && ctx_->oreOpacity != 255 ? 500 + overlay : -200,
              false, 255, nullptr);
    ++overlaysDrawn_;
}

// ===========================================================================
// Self test (RMG_RENDER_SELFTEST=1)
//
// Builds a tiny synthetic MapScene in-process - a 4x4 cell map with one 60x30
// tile block of known colours - renders it through the real pipeline and probes
// the framebuffer at the positions the geometry predicts. Gated by the
// environment variable only: the production path never looks at it.
// ===========================================================================
const Palette* SelfTestPalette()
{
    static Palette palette = []() {
        Palette p;
        for (int i = 0; i < 256; ++i)
        {
            p.Data[i].R = static_cast<uint8_t>(i);
            p.Data[i].G = static_cast<uint8_t>(i);
            p.Data[i].B = static_cast<uint8_t>(i);
            p.Data[i].Zero = 0;
        }
        // index 8: a recognisable steel blue, index 200: magenta marker
        p.Data[8].R = 40;
        p.Data[8].G = 80;
        p.Data[8].B = 120;
        p.Data[200].R = 255;
        p.Data[200].G = 0;
        p.Data[200].B = 255;
        return p;
    }();
    return &palette;
}

void BuildSelfTestScene(MapScene& scene)
{
    MapModel& map = scene.map;
    map.width = 4;
    map.height = 4;
    map.wph = map.width + map.height;
    map.localLeft = 1;
    map.localTop = 1;
    map.localWidth = 4;
    map.localHeight = 4;
    map.theater = "TEMPERATE";
    map.lighting = Lighting{};   // lighting off: the palette is used unscaled

    map.cells.assign(static_cast<size_t>(map.wph) * static_cast<size_t>(map.wph), Cell{});
    for (Cell& cell : map.cells)
    {
        cell.overlay = 0xFF;
        cell.unit = -1;
        cell.aircraft = -1;
        cell.structure = -1;
        cell.terrain = -1;
        cell.smudge = -1;
        cell.infantry[0] = cell.infantry[1] = cell.infantry[2] = -1;
    }

    // One 60x30 diamond whose rows follow the editor's TilePixels mask, filled
    // with index 8 and marked with two index-200 pixels on row 14.
    auto pixels = std::make_shared<std::vector<uint8_t>>(60 * 30, 0);
    auto ranges = std::make_shared<std::vector<ValidRange>>(30);
    for (int r = 0; r < 30; ++r)
    {
        const int first = 2 * (r > 14 ? r - 14 : 14 - r);
        const int last = 59 - first;
        (*ranges)[static_cast<size_t>(r)].First = static_cast<int16_t>(first);
        (*ranges)[static_cast<size_t>(r)].Last = static_cast<int16_t>(last);
        for (int c = first; c <= last; ++c)
            (*pixels)[static_cast<size_t>(r) * 60 + static_cast<size_t>(c)] = 8;
    }
    (*pixels)[14 * 60 + 30] = 200;
    (*pixels)[14 * 60 + 31] = 200;

    TileBlock block;
    block.hasValidImage = true;
    block.image = pixels;
    block.ranges = ranges;
    block.blockWidth = 60;
    block.blockHeight = 30;
    block.xMinusExX = 0;
    block.yMinusExY = 0;
    block.height = 0;
    block.rampType = 0;

    TileType tile;
    tile.tileSet = 0;
    tile.blocks.push_back(block);
    tile.tileBlockCount = 1;
    tile.height = 1;
    tile.width = 1;

    scene.tiles.tiles.push_back(tile);
    scene.tiles.tileSetStarts.push_back(0);
    scene.tiles.tileSetPalettes[0] = SelfTestPalette();

    for (Cell& cell : map.cells)
        cell.tileIndex = 0;
}

struct SelfTestRequest
{
    bool active = false;
    bool wrote = false;
};

SelfTestRequest& SelfTest()
{
    static SelfTestRequest request;
    return request;
}

bool SelfTestRequested()
{
    SelfTestRequest& request = SelfTest();
    if (request.active)
        return true;
    char value[16] = "";
    if (::GetEnvironmentVariableA("RMG_RENDER_SELFTEST", value, sizeof(value)) == 0)
        return false;
    request.active = (std::atoi(value) == 1) || _stricmp(value, "true") == 0;
    return request.active;
}

// Returns the value that follows `name` on the process command line. Kept
// dependency-free on purpose (no shell32 / CommandLineToArgvW): the self test is
// the only caller.
std::wstring CommandLineArgument(const wchar_t* name)
{
    std::wstring commandLine = ::GetCommandLineW();
    const size_t nameLength = wcslen(name);
    size_t pos = 0;
    while ((pos = commandLine.find(name, pos)) != std::wstring::npos)
    {
        pos += nameLength;
        size_t cursor = pos;
        while (cursor < commandLine.size() && commandLine[cursor] == L' ')
            ++cursor;
        std::wstring value;
        if (cursor < commandLine.size() && commandLine[cursor] == L'"')
        {
            const size_t close = commandLine.find(L'"', cursor + 1);
            if (close == std::wstring::npos)
                return std::wstring();
            value = commandLine.substr(cursor + 1, close - cursor - 1);
        }
        else
        {
            size_t end = cursor;
            while (end < commandLine.size() && commandLine[end] != L' ')
                ++end;
            value = commandLine.substr(cursor, end - cursor);
        }
        return value;
    }
    return std::wstring();
}

bool RunSelfTest(const std::wstring& path, std::string* error)
{
    // Unbuffered so a crash anywhere after this point still shows how far the
    // render got.
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::printf("SELFTEST begin: %ls\n", path.c_str());
    std::fflush(stdout);

    MapScene scene;
    BuildSelfTestScene(scene);

    const CropRect crop = ComputeCrop(scene.map, false);
    std::printf("SELFTEST crop: start=(%d,%d) end=(%d,%d) size=%dx%d offsets=(%d,%d)\n", crop.startX,
                crop.startY, crop.endX, crop.endY, crop.outputW, crop.outputH, crop.drawOffsetX,
                crop.drawOffsetY);

    std::vector<uint8_t> framebuffer(static_cast<size_t>(crop.outputW) * crop.outputH * 4, 0);
    RenderOptions selfTestOptions;
    SceneRenderer renderer(scene, selfTestOptions, crop, framebuffer);
    if (!renderer.Run(error))
        return false;

    const auto pixelAt = [&](int x, int y) -> Bgr {
        Bgr color;
        if (x < 0 || y < 0 || x >= crop.outputW || y >= crop.outputH)
            return color;
        return *reinterpret_cast<const Bgr*>(framebuffer.data() +
                                             (static_cast<size_t>(y) * crop.outputW + x) * 4);
    };

    // Probe every in-map cell: the tile block's marker must land where
    //   destX = ScreenX(x,y) - drawOffsetX + 1 + markerX
    //   destY = 15*(x+y) - drawOffsetY - 29 + markerY
    // says (the +1 / -29 are the blitter's (+61,+1) after the caller's -60/-30).
    // A block clipped at the left edge exercises the "srcRect.left = 1 -
    // destRect.left" quirk: the column that should sit at x = 0 is lost, so the
    // probe checks column 31 there and expects black at x = 0.
    int probed = 0;
    int matched = 0;
    int quirkCases = 0;
    for (int y = 0; y < scene.map.wph; ++y)
    {
        for (int x = 0; x < scene.map.wph; ++x)
        {
            if (!scene.map.IsCoordInMap(x, y))
                continue;
            const int destX = ScreenX(x, y, scene.map.wph) - crop.drawOffsetX + 1;
            const int destY = 15 * (x + y) - crop.drawOffsetY - 29;
            const int markerX = destX == -30 ? 31 : 30;
            const int mx = destX + markerX;
            const int my = destY + 14;
            if (mx < 0 || my < 0 || mx >= crop.outputW || my >= crop.outputH)
                continue;
            ++probed;
            const Bgr color = pixelAt(mx, my);
            bool ok = color.R == 255 && color.G == 0 && color.B == 255;
            if (destX == -30)
            {
                ++quirkCases;
                const Bgr clipped = pixelAt(0, my);
                if (clipped.B != 0 || clipped.G != 0 || clipped.R != 0)
                    ok = false;
            }
            if (ok)
                ++matched;
            else
                std::printf("SELFTEST marker MISMATCH at cell (%d,%d) -> (%d,%d): B=%d G=%d R=%d\n",
                            x, y, mx, my, color.B, color.G, color.R);
        }
    }

    // The crop corner must stay black (outside the map diamond).
    const Bgr corner = pixelAt(crop.outputW - 1, crop.outputH - 1);
    int nonBlack = 0;
    for (size_t i = 0; i < framebuffer.size(); i += 4)
    {
        if (framebuffer[i] != 0 || framebuffer[i + 1] != 0 || framebuffer[i + 2] != 0)
            ++nonBlack;
    }
    std::printf("SELFTEST markers: %d/%d matched (quirk cases %d); non-black pixels %d/%d; corner B=%d G=%d R=%d\n",
                matched, probed, quirkCases, nonBlack, crop.outputW * crop.outputH, corner.B, corner.G,
                corner.R);

    const bool ok = (crop.outputW == 240 && crop.outputH == 240 && probed > 0 && matched == probed &&
                     quirkCases > 0 && nonBlack > 0 && corner.B == 0 && corner.G == 0 &&
                     corner.R == 0);

    // Crop contract: the acceptance maps' LocalSize rectangles must produce the
    // reference PNG dimensions (see docs/ renderer design section 1, and the
    // rsov07ex numbers from the lead).
    const auto checkCrop = [](int width, int height, int left, int top, int localWidth,
                              int localHeight, int expectedW, int expectedH, bool fullMap) -> bool {
        MapModel map;
        map.width = width;
        map.height = height;
        map.wph = width + height;
        map.localLeft = left;
        map.localTop = top;
        map.localWidth = localWidth;
        map.localHeight = localHeight;
        const CropRect result = ComputeCrop(map, fullMap);
        const bool pass = result.outputW == expectedW && result.outputH == expectedH;
        std::printf("SELFTEST crop contract %dx%d: %dx%d (expected %dx%d) %s\n", width, height,
                    result.outputW, result.outputH, expectedW, expectedH, pass ? "ok" : "MISMATCH");
        return pass;
    };
    const bool cropA = checkCrop(60, 125, 3, 5, 54, 114, 3240, 3540, false);
    const bool cropB = checkCrop(98, 104, 4, 8, 87, 87, 5220, 2730, false);
    const bool cropFull = checkCrop(4, 4, 1, 1, 4, 4, 240, 135, true);
    const bool allOk = ok && cropA && cropB && cropFull;
    std::string writeError;
    const bool written = WriteRenderImage(path, crop.outputW, crop.outputH, framebuffer.data(), crop.outputW * 4, true, &writeError);
    std::printf("SELFTEST png: %s (%dx%d)%s%s\n", written ? "ok" : "FAILED", crop.outputW, crop.outputH,
                written ? "" : " - ", written ? "" : writeError.c_str());
    std::printf("SELFTEST %s\n", (allOk && written) ? "PASS" : "FAIL");
    if (error != nullptr && !allOk)
        *error = "renderer self test failed";
    return allOk && written;
}

// The env-var hook exists because the data half may not load a map yet: the
// CLI still has to be able to run the pixels-out half end to end. It only fires
// when RMG_RENDER_SELFTEST=1 and nothing has been written by DrawScene.
struct SelfTestHook
{
    ~SelfTestHook()
    {
        if (!SelfTestRequested() || SelfTest().wrote)
            return;
        std::wstring path = CommandLineArgument(L"--render-png");
        if (path.empty())
            path = L"maprender_selftest.png";
        std::string error;
        RunSelfTest(path, &error);
    }
};

SelfTestHook g_selfTestHook;

}   // namespace

// ===========================================================================
// DrawScene - the public entry point (MapRenderDraw.h).
// ===========================================================================
bool DrawScene(const MapScene& scene, const RenderOptions& options, std::string* error)
{
    if (error != nullptr)
        error->clear();

    if (SelfTestRequested())
    {
        // Gate for the pixels-out half before the data half can load a map.
        SelfTest().wrote = true;
        return RunSelfTest(options.outputPath, error);
    }

    if (scene.map.width <= 0 || scene.map.height <= 0 || scene.map.wph <= 0)
    {
        if (error != nullptr)
            *error = "map scene has no geometry";
        return false;
    }

    CropRect crop = ComputeCrop(scene.map, options.fullMap);
    if (options.frameMode && crop.fullMap && !scene.tiles.tiles.empty())
        crop = FitFrameworkCrop(scene, crop);
    if (crop.outputW <= 0 || crop.outputH <= 0)
    {
        if (error != nullptr)
            *error = "invalid output dimensions";
        return false;
    }
    if (options.outputPath.empty())
    {
        if (error != nullptr)
            *error = "no output path";
        return false;
    }

    // The export crop is inside a rendered viewport. Leave its first row and
    // column inside the surface to preserve DirectDraw's left/top clipping.
    CropRect surface = crop;
    ++surface.outputW;
    ++surface.outputH;
    --surface.drawOffsetX;
    --surface.drawOffsetY;
    const int pitch = surface.outputW * 4;
    std::vector<uint8_t> framebuffer(static_cast<size_t>(pitch) * surface.outputH, 0);
    SceneRenderer renderer(scene, options, surface, framebuffer);
    if (!renderer.Run(error))
        return false;

    return WriteRenderImage(options.outputPath, crop.outputW, crop.outputH, framebuffer.data() + pitch + 4,
                            pitch, options.lossless, error);
}

}   // namespace mrender
