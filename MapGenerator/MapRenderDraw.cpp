#include "pch.h"
#undef min
#undef max
// ============================================================================
// MapRenderDraw.cpp - DrawSceneToPng, the FA2sp draw pipeline (ddraw path).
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
//   loop4  redrawn tiles + smudges + overlays (bridge lift) + terrain objects +
//          building diamond strips + units + aircraft + infantry (2..0)
//   tail   alpha images
//
// plus the LocalSize / full-map crop maths of CFinalSunDlg::Body.cpp:1018-1211
// and the (-1,+15) composite shift of the surface -> bitmap copy
// (CIsoView::Body.cpp:5849-5890).
// ============================================================================

#include "MapRenderDraw.h"

#include "MapRenderAssets.h"
#include "MapRenderBlit.h"
#include "MapRenderIni.h"
#include "MapRenderPalette.h"
#include "MapRenderPng.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <set>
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
    crop.drawOffsetY = startPointY - 15;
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
// need a new import library; the search order is exeDir, the repo Release and
// the Supplementary folder, matching where the DLL ships.
// ---------------------------------------------------------------------------
struct VoxelApi
{
    void* (__stdcall* malloc)(unsigned int) = nullptr;
    void (__stdcall* free)(void*) = nullptr;
    void (__stdcall* create)() = nullptr;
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

    const std::wstring candidates[] = { dir + L"\\CncVxlRenderText.dll",
                                        dir + L"\\..\\..\\Release\\CncVxlRenderText.dll",
                                        dir + L"\\..\\..\\..\\Release\\CncVxlRenderText.dll",
                                        dir + L"\\..\\..\\Supplementary\\CncVxlRenderText.dll" };
    HMODULE module = nullptr;
    DWORD lastError = 0;
    for (const std::wstring& candidate : candidates)
    {
        // LoadLibrary does not normalise "..", so resolve the path first.
        wchar_t full[MAX_PATH] = L"";
        if (::GetFullPathNameW(candidate.c_str(), MAX_PATH, full, nullptr) == 0)
            continue;
        module = ::LoadLibraryW(full);
        if (module != nullptr)
            break;
        lastError = ::GetLastError();
    }
    if (module == nullptr)
    {
        static bool warned = false;
        if (!warned)
        {
            warned = true;
            char buffer[64] = "";
            std::snprintf(buffer, sizeof(buffer), "voxel dll load failed (%lu)\n",
                          static_cast<unsigned long>(lastError));
            ::OutputDebugStringA(buffer);
        }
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
                api.loadVpl != nullptr && api.loadVxl != nullptr && api.loadHva != nullptr &&
                api.prepare != nullptr && api.getImageFrame != nullptr &&
                api.getImageData != nullptr;
    return api;
}

std::string ArtImageIdFor(const IniFile& rules, const IniFile& art, const std::string& id)
{
    const std::string artId = ImageIdOf(rules, id);
    return ImageIdOf(art, artId);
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

// Splits one building image into its Width+Height-1 diamond strips
// (CLoadingExt::ClipAndLoadBuilding + ClipImageHorizontal).
void SplitBuildingStrips(const IndexedImage& full, int buildingWidth, int buildingHeight,
                         std::vector<IndexedImage>& out)
{
    const int parts = std::max(1, buildingWidth + buildingHeight - 1);
    out.clear();
    if (parts == 1 || full.fullWidth <= 0 || full.fullHeight <= 0)
    {
        out.push_back(full);
        out.back().clip.fullWidth = full.fullWidth;
        out.back().clip.leftOffset = 0;
        return;
    }

    const int bottomIdx = buildingWidth - 1;
    int left = 0;
    for (int i = 0; i < parts; ++i)
    {
        // DataExt.BottomCoords[i]
        const int coordX = i < buildingWidth ? buildingHeight - 1 : buildingHeight + buildingWidth - 2 - i;
        const int coordY = i < buildingWidth ? i : buildingWidth - 1;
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
        for (int y = 0; y < full.fullHeight; ++y)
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

// Art `Foundation=` -> footprint. Custom (non-rectangular) foundations are not
// in the model and fall back to 1x1 - a documented fidelity gap.
void FoundationSize(const IniFile& art, const std::string& artId, int& width, int& height)
{
    width = 1;
    height = 1;
    const std::string foundation = art.String(artId, "Foundation", "1x1");
    const size_t sep = foundation.find('x');
    if (sep == std::string::npos)
        return;
    const int w = std::atoi(foundation.substr(0, sep).c_str());
    const int h = std::atoi(foundation.substr(sep + 1).c_str());
    if (w > 0 && h > 0)
    {
        width = w;
        height = h;
    }
}

// DataExt.Width / Height: FA2sp fills the foundation as Height x Width.
void BuildingDims(const IniFile& art, const std::string& artId, int& width, int& height)
{
    FoundationSize(art, artId, height, width);
}

// ---------------------------------------------------------------------------
// Overlay type data (`[OverlayTypes]` order + art flags).
// ---------------------------------------------------------------------------
struct OverlayInfo
{
    std::string id;
    bool wall = false;
    bool veins = false;
    bool crate = false;
    bool tiberium = false;
    bool railRoad = false;
};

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
void OffsetInfantrySubcell(int& x, int& y, int subcell)
{
    switch (subcell)
    {
    case 0: x += 0;   y += 0;  break;
    case 1: x += 15;  y += 8;  break;
    case 2: x += -15; y += 8;  break;
    case 3: x += 7;   y += 15; break;
    case 4: x += -7;  y += 15; break;
    case 5: x += 0;   y += 0;  break;
    case 6: x += 15;  y += 23; break;
    case 7: x += -15; y += 23; break;
    default: break;
    }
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
    void ClearFramebuffer();
    void ProbeTmpCandidates();

    const TileType* TileAt(int index) const;
    const TileBlock* BlockAt(const TileType& tile, int subIndex) const;
    bool IsCellHidden(const Cell& cell) const;
    int LandType(int tileIndex, int subIndex) const;
    const OverlayInfo* OverlayAt(int overlay) const;
    const Palette* TileSetPalette(int tileSet);

    void BuildVisibleCells();
    void Loop1Tiles();
    void Loop2Smudges();
    void Loop3Shadows();
    void Loop4Objects();
    void DrawAlphaImages();

    void DrawSmudge(int x, int y, const std::string& id, const VisibleCell& info);
    void DrawTerrainObject(int x, int y, const std::string& id, bool shadow, const VisibleCell& info);
    void CollectBuildingParts(const BuildingRecord& building, const Cell& cell);
    void DrawUnit(int x, int y, const UnitRecord& unit, const Cell& cell, const VisibleCell& info,
                  bool shadow);
    void DrawInfantry(int x, int y, const InfantryRecord& infantry, const Cell& cell,
                      const VisibleCell& info, bool shadow);
    void DrawAircraft(int x, int y, const UnitRecord& aircraft, const Cell& cell,
                      const VisibleCell& info, bool shadow);
    void DrawOverlay(int cellX, int cellY, int overlay, int overlayData, int screenX, int screenY,
                     bool shadow, const VisibleCell& info);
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
    std::shared_ptr<const IndexedImage> RenderVoxel(const std::string& imageId, int nFacing,
                                                    bool shadow);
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
    IniFile art_;

    char theaterLetter_ = 'T';
    std::string theaterSuffix_;

    int bridgeSet_ = -10;
    int woodBridgeSet_ = -10;
    std::set<int> redrawExtraTileSets_;
    std::set<int> noHeightRedrawTileSets_;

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

    std::vector<OverlayInfo> overlays_;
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
    int64_t debugOverlayLines_ = 0;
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

    theaterLetter_ = TheaterSuffixLetter(scene_.map.theater);
    if (theaterLetter_ == 0)
        theaterLetter_ = 'T';

    std::string theater = Upper(scene_.map.theater);
    if (theater == "NEWURBAN")
        theater = "UBN";
    theaterSuffix_ = theater.substr(0, std::min<size_t>(3, theater.size()));

    // The model has no per-map `[OverlayTypes]` table; the rules section order
    // is the overlay index (Variables::RulesMap.ParseIndicies).
    if (const auto* entries = rules_.Entries("OverlayTypes"))
    {
        overlays_.reserve(entries->size());
        for (const auto& entry : *entries)
        {
            OverlayInfo info;
            info.id = entry.second;
            // FA2sp trims the trailing " (n)" index suffix.
            const size_t paren = info.id.find(" (");
            if (paren != std::string::npos)
                info.id = info.id.substr(0, paren);
            const std::string artId = rules_.String(info.id, "Image", info.id);
            info.wall = rules_.Bool(info.id, "Wall") || art_.Bool(artId, "Wall");
            info.veins = rules_.Bool(info.id, "IsVeins") || art_.Bool(artId, "IsVeins");
            info.crate = art_.Bool(artId, "Crate");
            info.tiberium = rules_.Bool(info.id, "Tiberium") || art_.Bool(artId, "Tiberium");
            info.railRoad = art_.Bool(artId, "RailRoad");
            overlays_.push_back(std::move(info));
        }
    }
}

void SceneRenderer::ReadTheaterConfig()
{
    // FAData.ini `[RedrawExtraTileSets<suffix>]` /
    // `[NoExtraHeightRedrawTileSets<suffix>]` and the theatre INI's
    // `[General] BridgeSet / WoodBridgeSet`. These live outside the shared data
    // model, so they are read through the public asset interface and degrade to
    // "no such tile set" when the file is unavailable.
    AssetLayer& assets = AssetLayer::Get();

    std::string theaterIni;
    if (assets.ReadIni(scene_.map.theater + "md.ini", theaterIni, true))
    {
        IniFile ini;
        ini.Parse(theaterIni);
        bridgeSet_ = ini.Int("General", "BridgeSet", -10);
        woodBridgeSet_ = ini.Int("General", "WoodBridgeSet", -10);
    }

    std::string fadata;
    if (assets.ReadIni("fadata.ini", fadata, false))
    {
        IniFile ini;
        ini.Parse(fadata);
        if (const auto* entries = ini.Entries("RedrawExtraTileSets" + theaterSuffix_))
            for (const auto& entry : *entries)
                redrawExtraTileSets_.insert(std::atoi(entry.second.c_str()));
        if (const auto* entries = ini.Entries("NoExtraHeightRedrawTileSets" + theaterSuffix_))
            for (const auto& entry : *entries)
                noHeightRedrawTileSets_.insert(std::atoi(entry.second.c_str()));
    }
}

void SceneRenderer::BuildLamps()
{
    // LightingSourceTint::CalculateMapLamps input: every powered-on structure
    // whose rules LightIntensity is non-zero.
    std::vector<LampSource> sources;
    if (palettes_->LightingEnabled())
    {
        for (const BuildingRecord& building : scene_.map.buildings)
        {
            if (!building.poweredOn)
                continue;
            const float intensity = static_cast<float>(rules_.Double(building.typeId, "LightIntensity", 0.0));
            if (std::fabs(intensity) <= 0.001f)
                continue;

            LampSource source;
            source.lightIntensity = intensity;
            source.lightVisibility = rules_.Int(building.typeId, "LightVisibility", 5000);
            source.lightRedTint = static_cast<float>(rules_.Double(building.typeId, "LightRedTint", 1.0));
            source.lightGreenTint = static_cast<float>(rules_.Double(building.typeId, "LightGreenTint", 1.0));
            source.lightBlueTint = static_cast<float>(rules_.Double(building.typeId, "LightBlueTint", 1.0));

            int width = 1;
            int height = 1;
            const std::string artId = rules_.String(building.typeId, "Image", building.typeId);
            BuildingDims(art_, artId, width, height);
            source.centerX = static_cast<float>(building.x) + height / 2.0f - 0.5f;
            source.centerY = static_cast<float>(building.y) + width / 2.0f - 0.5f;
            sources.push_back(source);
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
                 static_cast<double>(source.lightIntensity),
                 static_cast<int>(source.lightVisibility),
                 static_cast<double>(source.lightRedTint),
                 static_cast<double>(source.lightGreenTint),
                 static_cast<double>(source.lightBlueTint));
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
                cx < scene_.map.width && cy < scene_.map.height)
            {
                const size_t index = static_cast<size_t>(cx) +
                                     static_cast<size_t>(cy) * static_cast<size_t>(scene_.map.wph);
                const float ambient = index < lamps.size() ? lamps[index].ambient : 0.0f;
                float bestDistance = -1.0f;
                const LampSource* best = nullptr;
                for (const LampSource& source : sources)
                {
                    const float dx = static_cast<float>(cx) - source.centerX;
                    const float dy = static_cast<float>(cy) - source.centerY;
                    const float distance = dx * dx + dy * dy;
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
                         best != nullptr ? static_cast<int>(best->lightVisibility) : 0,
                         best != nullptr ? static_cast<double>(best->lightIntensity) : 0.0);
            }
            if (end == std::string::npos)
                break;
            start = end + 1;
        }
    }
    // The map lamps are computed but not applied by default: the reference
    // export has ambient-only lighting (a zeroed lamp table), because FA2sp's
    // setLighting() only runs CalculateMapLamps when the mode actually changes.
    // RMG_RENDER_LAMPS=0|1|2 selects off / full / ambient-half; the
    // --render-lamps CLI option overrides the environment when it is set.
    int lampMode = options_.lamps;
    if (lampMode < 0 || lampMode > 2)
        lampMode = 0;
    if (const char* value = std::getenv("RMG_RENDER_LAMPS"))
        if (options_.lamps == 0)
            lampMode = std::atoi(value);
    if (lampMode <= 0)
    {
        lampMode = 0;
        lamps.clear();
    }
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
    // DrawMap clears the back buffer to RGB(0,0,0) in map-render mode.
    std::memset(framebuffer_.data(), 0, framebuffer_.size());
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
    (void)error;
    recordObjects_ = std::getenv("RMG_RENDER_OBJECTS") != nullptr;
    if (const char* indexDump = std::getenv("RMG_RENDER_INDEXDUMP"))
        indexDumpId_ = indexDump;
    recordHeights_ = std::getenv("RMG_RENDER_HEIGHTMAP") != nullptr;
    if (const char* tileDump = std::getenv("RMG_RENDER_TILEDUMP"))
        std::sscanf(tileDump, "%d,%d", &tileDumpX_, &tileDumpY_);
    OpenDebugLog();
    LoadIni();
    ReadTheaterConfig();

    palettes_ = std::make_unique<PaletteManager>(scene_.map.lighting, scene_.rules,
                                                 LightingModeFor(options_.lighting));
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
    ctx_->preciseDepth = true;      // ExtConfigs::PreciseDepthCalculation = yes
    ctx_->lighting = palettes_->LightingEnabled();
    ctx_->renderingMap = true;
    ctx_->renderCurrentLayers = options_.currentLayers;

    ClearFramebuffer();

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

    BuildVisibleCells();
    Loop1Tiles();
    Loop2Smudges();
    Loop3Shadows();
    Loop4Objects();
    DrawAlphaImages();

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
    const std::wstring path = options_.exeDir + L"\\maprender_objects.txt";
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
    const std::wstring shadowPath = options_.exeDir + L"\\maprender_shadows.txt";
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
        for (int x = 0; x < xPlusY; ++x)
        {
            const int y = xPlusY - x;
            if (!isCoordInWindow(x, y) || !map.IsCoordInMap(x, y))
                continue;
            const Cell* cell = map.At(x, y);
            if (cell == nullptr)
                continue;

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

        cell.flag.redrawTerrain = 0;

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
            const Cell* blocked = map.At(info.x - i, info.y - i);
            if (blocked == nullptr)
                continue;
            if (virtualHeight - blocked->height >= 2 * i ||
                (i == 1 && blocked->flag.redrawTerrain && virtualHeight > blocked->height))
                cell.flag.redrawTerrain = 1;
        }
        for (int i = 0; i <= 2 + virtualHeight - cell.height + cell.height / 2; ++i)
        {
            if (const Cell* blocked = map.At(info.x - i - 1, info.y - i))
            {
                if (blocked->flag.redrawTerrain && virtualHeight - blocked->height >= 2 * std::max(1, i))
                    cell.flag.redrawTerrain = 1;
            }
            if (const Cell* blocked = map.At(info.x - i, info.y - i - 1))
            {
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
                            const Cell* nextNext = map.At(coord[0], coord[1]);
                            if (nextNext == nullptr)
                                continue;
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
    // ExtConfigs::InGameDisplay_Shadow is on by default, so the shadow layer
    // always runs. See the report about the shadow frame indices: they need the
    // SHP frame count, which the shared model does not expose yet, so every
    // MaskShadowPixels call below is disabled (the mask stays empty and
    // DrawShadowMask changes nothing).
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

        // FA2sp keeps three separate masks (shadowMask_Building_Infantry /
        // _Terrain / _Overlay) and sums them into shadowMask (Body.DrawObjects
        // 2605-2607), so terrain and overlay shadows are real. Measured here:
        // dropping both costs 0.92 pp, dropping only the overlay one changes
        // nothing on this map.
        if (cell.terrain >= 0 && cell.terrain < static_cast<int>(scene_.map.terrains.size()))
            DrawTerrainObject(info.screenX, info.screenY,
                              scene_.map.terrains[static_cast<size_t>(cell.terrain)].typeId, true, info);
        if (cell.overlay != 0xFF)
            DrawOverlay(info.x, info.y, cell.overlay, cell.overlayData, info.screenX, info.screenY, true,
                        info);
        if (cell.unit >= 0 && cell.unit < static_cast<int>(scene_.map.units.size()))
            DrawUnit(info.screenX, info.screenY, scene_.map.units[static_cast<size_t>(cell.unit)], cell,
                     info, true);
    }

    for (size_t i = 0; i < shadowMask_.size(); ++i)
    {
        shadowMask_[i] = static_cast<uint8_t>(shadowMask_[i] + shadowMaskBuildingInfantry_[i]);
        shadowMask_[i] = static_cast<uint8_t>(shadowMask_[i] + shadowMaskTerrain_[i]);
        shadowMask_[i] = static_cast<uint8_t>(shadowMask_[i] + shadowMaskOverlay_[i]);
        // Measured A/B: clamping the composed sum to 1 costs 0.07 pp, so
        // overlapping shadows really do accumulate darker (FA2sp sums the three
        // masks into shadowMask at Body.DrawObjects.cpp:2605-2607).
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
                    BlitTerrain(*ctx_, x1 + subTile->xMinusExX, y1 + subTile->yMinusExY, *subTile, pal,
                                IsCellHidden(cell) ? 128 : 255, &shadowMask_, &shadowHeightMask_,
                                static_cast<uint8_t>(height), nullptr, tileSetOri, &objectOverlapMask_);
                }
            }
        }

        // --- smudges under a redrawn tile ---
        if (cell.flag.redrawTerrain && cell.smudge >= 0 &&
            cell.smudge < static_cast<int>(scene_.map.smudges.size()))
        {
            DrawSmudge(info.screenX, info.screenY,
                       scene_.map.smudges[static_cast<size_t>(cell.smudge)].typeId, info);
        }

        // --- overlays ---
        if (cell.overlay != 0xFF)
            DrawOverlay(info.x, info.y, cell.overlay, cell.overlayData, info.screenX, info.screenY,
                        false, info);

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

// ---------------------------------------------------------------------------
// Image loading
// ---------------------------------------------------------------------------
std::shared_ptr<const IndexedImage> SceneRenderer::LoadShp(const std::string& file, int frame,
                                                           const Palette* palette)
{
    std::string key = file;
    key += '#';
    key += std::to_string(frame);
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
    const std::wstring path = options_.exeDir + L"\\" + std::wstring(name, name + std::strlen(name));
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
    const std::wstring stem = options_.exeDir + L"\\maprender_index";
    const std::wstring pgmPath =
        stem + L"_" + std::to_wstring(indexDumpCount_) + L".pgm";
    std::FILE* pgm = nullptr;
    if (::_wfopen_s(&pgm, pgmPath.c_str(), L"wb") != 0 || pgm == nullptr)
        return;
    std::fprintf(pgm, "P5\n%d %d\n255\n", static_cast<int>(image.fullWidth),
                 static_cast<int>(image.fullHeight));
    std::fwrite(image.pixels.data(), 1, image.pixels.size(), pgm);
    std::fclose(pgm);

    const std::wstring textPath = options_.exeDir + L"\\maprender_index.txt";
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
    const std::string artId = ImageIdOf(rules_, id);
    const std::string imageId = ImageIdOf(art_, artId);
    const Palette* palette = BasePalette(artId, "iso");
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
    const int rampType = RampType(scene_.tiles, info.cell->IsoTileTypeIndex(), info.cell->tileSubIndex);
    y += GetRampYOffset(rampType);
    SetBlitTag("terrain", id);   // also tags the shadow record below

    const std::string artId = ImageIdOf(rules_, id);
    const std::string imageId = ImageIdOf(art_, artId);
    const bool customPalette = art_.Get(artId, "Palette") != nullptr;
    const bool tiberiumTree = rules_.Bool(id, "SpawnsTiberium");
    const int extraLightType = tiberiumTree ? 6 : (customPalette ? 5 : -1);
    const Palette* palette = BasePalette(artId, "iso");

    if (shadow)
    {
        // Shadow frame, same dest position as the body (MaskShadowPixels adds
        // the blitter's own offsets).
        const std::string file = ResolveObjectShpFile(imageId, false);
        // Shadow presence: !rules.NoShadow && art.Shadow (default true).
        if (rules_.Bool(id, "NoShadow") || !art_.Bool(artId, "Shadow", true))
        {
            ++shadowSkippedNoFlag_;
            return;
        }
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

    // Alpha image (smoke / glow) is queued for the tail pass when the model can
    // name it; LoadAlphaImage needs the art's AlphaImage key.
    if (art_.Bool(artId, "AlphaImage"))
        QueueAlphaImage(x - image->fullWidth / 2, y - image->fullHeight / 2, nullptr);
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

// Voxel vehicle image, exactly the CLoadingExt::LoadVehicleOrAircraft recipe:
//   actFacing = (facing + facings - 2 * facings / 8) % facings
//   nIndex    = actFacing * 4                    (ExtConfigs::ExtFacings off)
//   PrepareVXLCache(nIndex, 0, 0, 0, 0, VanillaShadow, tilt, 0/0 tilt dir)
//   Get[Shadow]ImageFrame -> rect, Get[Shadow]ImageData -> 8-bit indices
//   paste the rect into a 256x256 canvas (CLoadingExt::VXL_Add/VXL_GetAndClear)
std::shared_ptr<const IndexedImage> SceneRenderer::RenderVoxel(const std::string& imageId, int nFacing,
                                                              bool shadow)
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
            api.loadVpl(bytes.data());
        }
    }

    const std::string key = imageId + "#" + std::to_string(nFacing) + (shadow ? "#s" : "#b");
    const auto cached = voxelCache_.find(key);
    if (cached != voxelCache_.end())
        return cached->second;

    constexpr int kFacings = 8;    // ExtConfigs::ExtFacings off
    constexpr int kCanvas = 256;   // VXL_GetAndClear's 0x100 x 0x100 plane
    const int actFacing = ((nFacing % kFacings) + kFacings - 2 * kFacings / 8) % kFacings;
    const unsigned int index = static_cast<unsigned int>(actFacing) * 4;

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

    // VanillaShadow: FA2sp passes mainBody && !InGameDisplay_Shadow_OnGround, and
    // that FAData switch is absent here, so it is true.
    api.prepare(index, 0, 0, 0, 0, true, 0.0f, 0.0f);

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
                 imageId.c_str(), nFacing, actFacing, index, width, height, offsetX, offsetY, nonZero,
                 shadow ? 1 : 0);
        ++debugObjectLines_;
    }

    voxelCache_.emplace(key, image);
    return image;
}

// ---------------------------------------------------------------------------
// Buildings
// ---------------------------------------------------------------------------
void SceneRenderer::CollectBuildingParts(const BuildingRecord& building, const Cell& cell)
{
    const std::string id = building.typeId;
    if (options_.ignoreObjects && rules_.Bool(id, "InvisibleInGame"))
    {
        ++buildingsSkipped_;
        return;
    }

    const std::string artId = ImageIdOf(rules_, id);
    const bool isTerrainPalette = art_.Bool(artId, "TerrainPalette");
    const bool wall = rules_.Bool(id, "Wall");
    const bool gate = rules_.Bool(id, "Gate");
    const int loopStart = art_.Int(artId, "LoopStart", 0);
    const int techLevel = rules_.Int(id, "TechLevel");
    const bool bunker = rules_.Bool(id, "CanOccupyFire");
    const bool turret = rules_.Bool(id, "Turret") || rules_.Bool(id, "TurretAnimIsVoxel");
    const int facingCount = turret ? 8 : 1;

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
    int normalFrame = gate ? 0 : loopStart;
    int frame = normalFrame;
    std::string paletteName = art_.String(artId, "Palette", isTerrainPalette ? "iso" : "unit");
    switch (status)
    {
    case kGbinDamaged:
        frame = gate ? art_.Int(artId, "GateStages", 0) + 1
                     : (wall ? loopStart - 1 : loopStart + 1 + (bunker && techLevel > -1 ? 2 : 0));
        break;
    case kGbinRubble:
        frame = loopStart + 3;
        paletteName = art_.String(artId, "RubblePalette", "iso");
        break;
    case kGbinGarrisonDamaged:
        frame = loopStart + 2;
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
    const Palette* basePalette = PaletteByName(paletteName);

    std::string file;
    int frameUsed = frame;
    std::shared_ptr<const IndexedImage> image =
        LoadObjectImage(imageId, frame, basePalette, true, &file, &frameUsed, true);
    frame = frameUsed;
    if (!image && status != kGbinNormal)
    {
        // Damaged / rubble frames do not exist for every building (the editor
        // clamps them to the normal frame as well); fall back to the body.
        image = LoadObjectImage(imageId, normalFrame, basePalette, true, &file, &frameUsed, true);
        frame = frameUsed;
        status = kGbinNormal;
    }
    if (!image)
    {
        ++buildingsSkipped_;
        DebugLog("[draw] building %s (%d,%d) status %d frame %d: no image (id %s)\n", id.c_str(),
                 building.x, building.y, status, frame, imageId.c_str());
        return;
    }

    IndexedImage trimmed = *image;
    TrimImageEdges(trimmed);

    int width = 1;
    int height = 1;
    BuildingDims(art_, artId, width, height);

    std::vector<IndexedImage> strips;
    SplitBuildingStrips(trimmed, width, height, strips);

    // Shadow strips: the shadow frame has the same geometry, so it is clipped
    // the same way and masked at the same draw position (loop 3, under
    // everything loop 4 draws).
    std::vector<IndexedImage> shadowStrips;
    const bool shadowEnabled = !rules_.Bool(id, "NoShadow") && art_.Bool(artId, "Shadow", true);
    if (shadowEnabled)
        if (const std::shared_ptr<const IndexedImage> shadow = LoadShadowFrame(file, frame, basePalette))
    {
        IndexedImage trimmedShadow = *shadow;
        TrimImageEdges(trimmedShadow);
        SplitBuildingStrips(trimmedShadow, width, height, shadowStrips);
    }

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
    const int rampType = RampType(scene_.tiles, cell.IsoTileTypeIndex(), cell.tileSubIndex);
    const int x1 = ScreenX(building.x, building.y, scene_.map.wph) - crop_.drawOffsetX;
    int y1 = 15 * (building.x + building.y) - 15 * cell.height - crop_.drawOffsetY;
    y1 += GetRampYOffset(rampType);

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

    for (size_t i = 0; i < strips.size(); ++i)
    {
        const int index = static_cast<int>(i);
        const int coordX = index < width ? height - 1 : height + width - 2 - index;
        const int coordY = index < width ? index : width - 1;
        const int targetX = building.x + coordX;
        const int targetY = building.y + coordY;
        int targetPos = scene_.map.CoordIndex(building.x, building.y);
        if (scene_.map.IsCoordInMap(targetX, targetY) && scene_.map.At(targetX, targetY) != nullptr)
            targetPos = scene_.map.CoordIndex(targetX, targetY);

        PendingBuildingPart part;
        part.image = std::make_shared<IndexedImage>(std::move(strips[i]));
        part.palette = litPalette;
        part.id = artId;
        part.drawX = x1 - part.image->clip.fullWidth / 2 + part.image->clip.leftOffset;
        part.drawY = y1;
        buildingParts_[targetPos].push_back(std::move(part));
        ++buildingStripsQueued_;

        if (i < shadowStrips.size() && shadowEnabled)
        {
            const IndexedImage& shadowStrip = shadowStrips[i];
            MaskObjectShadow(x1 - shadowStrip.clip.fullWidth / 2 + shadowStrip.clip.leftOffset,
                             y1 - shadowStrip.fullHeight / 2, shadowStrip, cell.height,
                             shadowMaskBuildingInfantry_);
        }
    }
}

// ---------------------------------------------------------------------------
// Units
// ---------------------------------------------------------------------------
void SceneRenderer::DrawUnit(int x, int y, const UnitRecord& unit, const Cell& cell,
                             const VisibleCell& info, bool shadow)
{
    const int rampType = RampType(scene_.tiles, cell.IsoTileTypeIndex(), cell.tileSubIndex);
    y += GetRampYOffset(rampType);

    const std::string artId = ImageIdOf(rules_, unit.typeId);
    const std::string imageId = ArtImageIdFor(rules_, art_, unit.typeId);
    if (imageId.empty())
        return;
    const int facingCount = std::max(1, art_.Int(artId, "Facings", 8));
    const int nFacing = (unit.facing * facingCount / 256) % facingCount;

    // Voxel vehicles go through CncVxlRenderText.dll (the same rasteriser the
    // editor uses) instead of the SHP path. The DLL output is a 256x256 canvas
    // whose centre is the cell anchor, exactly like CLoadingExt's VXL_Add /
    // VXL_GetAndClear pair, so the draw offset is FullWidth/2 = 128.
    if (art_.Bool(artId, "Voxel"))
    {
        if (shadow && rules_.Bool(unit.typeId, "NoShadow"))
            return;
        const std::shared_ptr<const IndexedImage> image = RenderVoxel(imageId, nFacing, shadow);
        if (!image)
            return;
        if (shadow)
        {
            MaskObjectShadow(x - image->fullWidth / 2, y - image->fullHeight / 2 + 15, *image,
                             cell.height, shadowMaskBuildingInfantry_);
            return;
        }
        const int lift = unit.isAboveGround == "1" ? 60 : 0;
        SetBlitTag("unit", imageId);
        DrawImage(x - image->fullWidth / 2, y - image->fullHeight / 2 + 15 - lift, image,
                  BasePalette(artId, "unit"), ToBgr(unit.house), 0, true, 255,
                  info.aroundRedrawCell ? &objectOverlapMask_ : nullptr);
        return;
    }

    if (shadow)
        return;   // shadow frame index not available, see the report

    std::shared_ptr<const IndexedImage> image = LoadObjectImage(
        imageId, nFacing, BasePalette(artId, "unit"), true, nullptr, nullptr, true);
    if (!image)
        return;

    const int lift = unit.isAboveGround == "1" ? 60 : 0;
    SetBlitTag("unit", imageId);
    DrawImage(x - image->fullWidth / 2, y - image->fullHeight / 2 + 15 - lift, image,
              BasePalette(artId, "unit"), ToBgr(unit.house), 0, true, 255,
              info.aroundRedrawCell ? &objectOverlapMask_ : nullptr);
}

void SceneRenderer::DrawInfantry(int x, int y, const InfantryRecord& infantry, const Cell& cell,
                                 const VisibleCell& info, bool shadow)
{
    const int rampType = RampType(scene_.tiles, cell.IsoTileTypeIndex(), cell.tileSubIndex);
    const int nFacing = 7 - (infantry.facing / 32) % 8;

    const std::string artId = ImageIdOf(rules_, infantry.typeId);
    std::string imageId = ImageIdOf(art_, artId);
    if (rules_.Bool(infantry.typeId, "AlternateTheaterArt"))
        imageId += theaterLetter_;

    const std::string sequence = art_.String(imageId, "Sequence", "");
    const std::string guard = art_.String(sequence, "Guard", "0,1,1");
    int frameStart = 0;
    int frameCount = 1;
    int frameStep = 1;
    sscanf_s(guard.c_str(), "%d,%d,%d", &frameStart, &frameCount, &frameStep);
    (void)frameCount;
    const int frame = frameStart + nFacing * frameStep;
if (debugLog_ != nullptr && debugObjectLines_ < 400)
{
    DebugLog("[draw] infantry %-10s art=%-10s seq=%s guard=%s facing=%d frame=%d\n",
             infantry.typeId.c_str(), imageId.c_str(), sequence.c_str(), guard.c_str(), nFacing,
             frame);
    ++debugObjectLines_;
}

    if (shadow)
        return;   // shadow frame index not available, see the report

    const Palette* palette = BasePalette(artId, "unit");
    std::shared_ptr<const IndexedImage> image =
        LoadObjectImage(imageId, frame, palette, true, nullptr, nullptr, true);
    if (debugLog_ != nullptr && debugObjectLines_ < 400)
    {
        int nonZero = 0;
        if (image)
            for (uint8_t px : image->pixels)
                if (px != 0)
                    ++nonZero;
        DebugLog("[draw] infantry %-10s loaded=%d %dx%d nz=%d frame=%d pal=%s\n",
                 infantry.typeId.c_str(), image ? 1 : 0,
                 image ? image->fullWidth : 0, image ? image->fullHeight : 0, nonZero, frame,
                 palette != nullptr ? "ok" : "null");
        ++debugObjectLines_;
    }
    if (!image)
        return;

    int x1 = x;
    int y1 = y;
    OffsetInfantrySubcell(x1, y1, infantry.subCell);
    if (infantry.isAboveGround == "1")
        y1 -= 60;

    const bool infantryRemap = art_.Bool(artId, "Remapable", true);
    SetBlitTag("infantry", imageId);
    DrawImage(x1 - image->fullWidth / 2, y1 - image->fullHeight / 2 + 15, image, palette,
              ToBgr(infantry.house), 1, infantryRemap, 255,
              info.aroundRedrawCell ? &objectOverlapMask_ : nullptr);
    (void)rampType;
}

void SceneRenderer::DrawAircraft(int x, int y, const UnitRecord& aircraft, const Cell& cell,
                                 const VisibleCell& info, bool shadow)
{
    const int rampType = RampType(scene_.tiles, cell.IsoTileTypeIndex(), cell.tileSubIndex);
    y += GetRampYOffset(rampType);

    const std::string artId = ImageIdOf(rules_, aircraft.typeId);
    const std::string imageId = ArtImageIdFor(rules_, art_, aircraft.typeId);
    if (imageId.empty())
        return;
    const int facingCount = std::max(1, art_.Int(artId, "Facings", 8));
    const int nFacing = (aircraft.facing * facingCount / 256) % facingCount;

    if (shadow)
        return;

    const Palette* palette = BasePalette(artId, "unit");
    std::shared_ptr<const IndexedImage> image =
        LoadObjectImage(imageId, nFacing, palette, true, nullptr, nullptr, true);

    if (!image)
        return;

    SetBlitTag("aircraft", imageId);
    DrawImage(x - image->fullWidth / 2, y - image->fullHeight / 2 + 15, image, palette,
              ToBgr(aircraft.house), 2, true, 255,
              info.aroundRedrawCell ? &objectOverlapMask_ : nullptr);}

// ---------------------------------------------------------------------------
// Overlays
// ---------------------------------------------------------------------------
void SceneRenderer::DrawOverlay(int cellX, int cellY, int overlay, int overlayData, int screenX,
                                int screenY, bool shadow, const VisibleCell& info)
{
    const OverlayInfo* overlayInfo = OverlayAt(overlay);
    if (overlayInfo == nullptr || overlayInfo->id.empty())
        return;
    if (options_.ignoreObjects && rules_.Bool(overlayInfo->id, "IsRubble"))
        return;

    const std::string artId = ImageIdOf(rules_, overlayInfo->id);
    const bool isOreOverlay = overlayInfo->tiberium;

    if (shadow)
    {
        if (IsBridgeOverlay(overlay))
            return;
        const Palette* baseForShadow = BasePalette(artId, "iso");
        if (rules_.Bool(overlayInfo->id, "NoShadow") || !art_.Bool(artId, "Shadow", true))
            return;
        const std::string file = ResolveObjectShpFile(artId, false);
        if (const std::shared_ptr<const IndexedImage> shadowImage =
                LoadShadowFrame(file, overlayData, baseForShadow))
        {
            const int y1 = screenY + GetOverlayDrawOffset(overlayInfo, overlay, overlayData);
            MaskObjectShadow(screenX - shadowImage->fullWidth / 2,
                             y1 - shadowImage->fullHeight / 2, *shadowImage, info.cell->height,
                             shadowMaskOverlay_);
        }
        return;
    }

    // CLoadingExt::LoadOverlay decides the base palette *before* loading the
    // art, and it depends on how the file resolves:
    //   * "{ArtID}{theatreExtension}" found -> iso{SUFFIX}.pal
    //   * only "{ArtID}.shp" found          -> unit{SUFFIX}.pal
    //   * Tiberium / veins / veinhole       -> temperat.pal (and no lighting)
    AssetLayer& assets = AssetLayer::Get();
    const char* theatreExtension = TheaterFileExtension(theaterLetter_);
    const bool hasTheatreArt = assets.HasFile(artId + theatreExtension);
    const bool oreLike = isOreOverlay || overlayInfo->veins ||
                         rules_.Bool(overlayInfo->id, "IsVeinholeMonster");
    std::string baseName = "iso";
    if (oreLike)
        baseName = "temperat";
    else if (!hasTheatreArt && assets.HasFile(artId + ".shp"))
        baseName = "unit";
    const Palette* palette = PaletteByName(baseName);
    std::shared_ptr<const IndexedImage> image = LoadObjectShp(artId, overlayData, palette, false);
    if (!image)
    {
        ++overlaysSkipped_;
        if (debugObjectLines_ < 60)
        {
            DebugLog("[draw] overlay %-12s art=%-12s data=%d: no image\n", overlayInfo->id.c_str(),
                     artId.c_str(), overlayData);
            ++debugObjectLines_;
        }
        return;
    }

    // The palette is resolved here (not inside the blitter) so the ore / veins
    // rule can skip lighting, exactly like PalettesManager::GetOverlayPalette.
    const Palette* litPalette = palettes_->GetOverlayPalette(
        palette,
        CellLocation{ static_cast<short>(cellX), static_cast<short>(cellY),
                      static_cast<short>(info.cell->height) },
        overlay, oreLike);
    if (debugOverlayLines_ < 400)
    {
        // Overlay base palette check: CLoadingExt::LoadOverlay wants
        // iso{SUFFIX}.pal (temperat.pal for ore), and GetOverlayPalette then
        // resets 16..31, applies lighting and tints (nothing at all for ore).
        DebugLog("[draw] overlay %-12s data=%d frame=%d %dx%d pal=%s ext=%d base1=(%d,%d,%d) lit1=(%d,%d,%d) "
                 "base8=(%d,%d,%d) lit8=(%d,%d,%d) ore=%d\n",
                 overlayInfo->id.c_str(), overlayData, overlayData, image->fullWidth,
                 image->fullHeight, baseName.c_str(), hasTheatreArt ? 1 : 0,
                 palette->Data[1].R, palette->Data[1].G, palette->Data[1].B, litPalette->Data[1].R,
                 litPalette->Data[1].G, litPalette->Data[1].B, palette->Data[8].R,
                 palette->Data[8].G, palette->Data[8].B, litPalette->Data[8].R,
                 litPalette->Data[8].G, litPalette->Data[8].B, oreLike ? 1 : 0);
        ++debugOverlayLines_;
    }

    const bool bridge = IsBridgeOverlay(overlay);
    int x1 = screenX;
    int y1 = screenY;
    y1 += GetOverlayDrawOffset(overlayInfo, overlay, overlayData);

    int drawCellX = cellX;
    int drawCellY = cellY;
    int drawHeight = info.cell->height;
    if (bridge)
    {
        // Body.DrawObjects.cpp:2829-2851 draws the overlay belonging to cell N
        // at (x_{N-1}, y_{N-1} + 30) - i.e. at N's own screen position - lifted
        // by (Height(N) - Height(N.west-south neighbour)) * 15. There is no extra
        // +30 shift of the art: the +30 in FA2sp is what converts the
        // preceding cell's y into this cell's y.
        const Cell* prevCell = scene_.map.At(cellX - 1, cellY - 1);
        if (prevCell != nullptr)
            y1 -= (info.cell->height - prevCell->height) * 15;
        drawCellX = cellX;
        drawCellY = cellY;
        drawHeight = info.cell->height;
    }

    ctx_->currentCell.x = static_cast<short>(drawCellX);
    ctx_->currentCell.y = static_cast<short>(drawCellY);
    ctx_->currentCell.height = static_cast<short>(drawHeight);
    SetBlitTag("overlay", artId);
    DrawImage(x1 - image->fullWidth / 2, y1 - image->fullHeight / 2, image, litPalette, Bgr{},
              -200, false, 255, nullptr);
    ++overlaysDrawn_;
    if (debugObjectLines_ < 60)
    {
        DebugLog("[draw] overlay %-12s art=%-12s data=%d %dx%d draw=(%d,%d) cell=(%d,%d) bridge=%d ore=%d\n",
                 overlayInfo->id.c_str(), artId.c_str(), overlayData, image->fullWidth,
                 image->fullHeight, x1 - image->fullWidth / 2, y1 - image->fullHeight / 2, cellX, cellY,
                 bridge ? 1 : 0, isOreOverlay ? 1 : 0);
        ++debugOverlayLines_;
    }
    ctx_->currentCell.x = static_cast<short>(cellX);
    ctx_->currentCell.y = static_cast<short>(cellY);
    ctx_->currentCell.height = static_cast<short>(info.cell->height);
}

// CLoadingExt::GetVehicleOrAircraftFileID / GetTerrainOrSmudgeFileID - see
// ArtImageIdFor above.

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
    const bool written = WritePng(path, crop.outputW, crop.outputH, framebuffer.data(), &writeError);
    std::printf("SELFTEST png: %s (%dx%d)%s%s\n", written ? "ok" : "FAILED", crop.outputW, crop.outputH,
                written ? "" : " - ", written ? "" : writeError.c_str());
    std::printf("SELFTEST %s\n", (allOk && written) ? "PASS" : "FAIL");
    if (error != nullptr && !allOk)
        *error = "renderer self test failed";
    return allOk && written;
}

// The env-var hook exists because the data half may not load a map yet: the
// CLI still has to be able to run the pixels-out half end to end. It only fires
// when RMG_RENDER_SELFTEST=1 and nothing has been written by DrawSceneToPng.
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
// DrawSceneToPng - the public entry point (MapRenderDraw.h).
// ===========================================================================
bool DrawSceneToPng(const MapScene& scene, const RenderOptions& options, std::string* error)
{
    if (error != nullptr)
        error->clear();

    if (SelfTestRequested())
    {
        // Gate for the pixels-out half before the data half can load a map.
        SelfTest().wrote = true;
        return RunSelfTest(options.outputPng, error);
    }

    if (scene.map.width <= 0 || scene.map.height <= 0 || scene.map.wph <= 0)
    {
        if (error != nullptr)
            *error = "map scene has no geometry";
        return false;
    }

    const CropRect crop = ComputeCrop(scene.map, options.fullMap);
    if (crop.outputW <= 0 || crop.outputH <= 0)
    {
        if (error != nullptr)
            *error = "invalid output dimensions";
        return false;
    }
    if (options.outputPng.empty())
    {
        if (error != nullptr)
            *error = "no output path";
        return false;
    }

    std::vector<uint8_t> framebuffer(static_cast<size_t>(crop.outputW) * static_cast<size_t>(crop.outputH) * 4,
                                     0);
    SceneRenderer renderer(scene, options, crop, framebuffer);
    if (!renderer.Run(error))
        return false;

    return WritePng(options.outputPng, crop.outputW, crop.outputH, framebuffer.data(), error);
}

}   // namespace mrender
