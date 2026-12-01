#pragma once
// ============================================================================
// MapRenderPalette.h - lighting / palette remap / house colour.
//
// MapRenderLighting.h evaluates the scene's light. This manager caches the
// resulting palettes using the software blitter's 1/256 multipliers.
//
// Palettes handed out here are owned by the manager and stay valid until it is
// destroyed, which is what the blit context relies on.
// ============================================================================

#include "MapRenderLighting.h"
#include "MapRenderModel.h"

#include <array>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>

namespace mrender
{
// CIsoViewExt::CurrentDrawCellLocation.
struct CellLocation
{
    short x = 0;
    short y = 0;
    short height = 0;
};

using MapLighting::LampSource;
using MapLighting::LampTint;

class PaletteManager
{
public:
    // `lightingMode` is CFinalSunDlgExt::CurrentLighting: 31000 none (unused,
    // 31001 normal, 31002 lightning storm, 31003 dominator).  The FA2sp
    // renderer dialog's Normal/LightningStorm/Dominator options call
    // setLighting() with exactly these values.
    PaletteManager(const Lighting& lighting, const ObjectRules& rules, int lightingMode, bool tintUnitColor);

    bool LightingEnabled() const { return lighting_.enabled; }
    int LightingMode() const { return lightingMode_; }

    // PalettesManager::GetPalette (also the "lighting off" path of the others).
    const Palette* GetPalette(const Palette* origin, Bgr color, bool remap);

    // PalettesManager::GetObjectPalette. `isopal` is the editor's
    // "palette is already tinted" shortcut; the ddraw draw pipeline never uses
    // it, so the parameter exists for signature fidelity only.
    const Palette* GetObjectPalette(const Palette* origin, Bgr color, bool remap, CellLocation location,
                                    bool isopal = false, int extraLightType = -1);

    // PalettesManager::GetOverlayPalette. The remapable-wall-colour branch needs
    // per-cell data the model does not carry, so `remapColor` is supplied by the
    // caller (black + remap=false reproduces the common case).
    const Palette* GetOverlayPalette(const Palette* origin, CellLocation location, int overlay, bool isOre);

    // Lamp table (CMapDataExt::CellDataExts[i].Lighting), indexed like the map
    // cell array: x + y * wph.
    void SetLamps(std::vector<LampTint>&& lamps, int wph);
    // Map-lamp application mode. Use full tint for default exports.
    // 0 = off, 1 = full tint, 2 = diagnostic half ambient without RGB tint.
    void SetLampMode(int mode) { lampMode_ = mode; }
    int LampMode() const { return lampMode_; }
    LampTint ApplyLamp(int x, int y) const;

    // LightingSourceTint::CalculateMapLamps. Fills one LampTint per cell of the
    // wph x wph grid; cells outside the map diamond stay zero.
    static void CalculateMapLamps(const std::vector<LampSource>& sources, int width, int height, int wph,
                                  int lightingMode, std::vector<LampTint>& out);

    // PaletteCache::CalculatedRemapableColors (indices 16..31 of a house colour).
    const Bgr* RemapableColors(Bgr color);

private:
    struct Key
    {
        const Palette* origin = nullptr;
        uint16_t r = 0, g = 0, b = 0;
        uint8_t isObject = 0;
        uint8_t colorR = 0, colorG = 0, colorB = 0;

        bool operator==(const Key& other) const
        {
            return origin == other.origin && r == other.r && g == other.g && b == other.b &&
                   isObject == other.isObject && colorR == other.colorR && colorG == other.colorG &&
                   colorB == other.colorB;
        }
    };

    struct KeyHash
    {
        size_t operator()(const Key& key) const noexcept;
    };

    using Mults = MapLighting::Rgb;
    const Palette* GetOrCreate(const Palette* origin, const Bgr* remapped, const Mults& mults,
                              bool isObject, uint8_t r, uint8_t g, uint8_t b);
    Mults AdjustLighting(CellLocation location, bool tint, int extraLightType) const;

    const Palette* Lookup(const Palette* origin, const Bgr& color, bool remap, const Mults& mults,
                          bool isObject);

    Lighting lighting_;
    ObjectRules rules_;
    int lightingMode_ = 31001;
    bool tintUnitColor_ = false;

    std::unordered_map<Key, std::unique_ptr<Palette>, KeyHash> cache_;
    std::unordered_map<uint32_t, std::array<Bgr, 16>> remapCache_;

    std::vector<LampTint> lamps_;
    int lampWph_ = 0;
    int lampMode_ = 0;
};

// Compatibility aliases used by the draw code.
using LightingSourceTint = LampTint;

}   // namespace mrender
