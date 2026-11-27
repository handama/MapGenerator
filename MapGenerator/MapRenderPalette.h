#pragma once
// ============================================================================
// MapRenderPalette.h - lighting / palette remap / house colour.
//
// Port of FA2sp\Miscs\Palettes.cpp for the ddraw drawing path:
//   * LightingPalette::AdjustLighting / RemapColors / TintColors
//   * PalettesManager::GetPalette / GetObjectPalette / GetOverlayPalette
//   * PaletteCache::GetOrCreate (the mult = int(clamp(mult*ambient,0,2)*256)
//     quantisation and the (src*mult)>>8 blend are part of the output)
//   * LightingSourceTint::CalculateMapLamps (per-cell lamp accumulation)
//
// Palettes handed out here are owned by the manager and stay valid until it is
// destroyed, which is what the blit context relies on.
// ============================================================================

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

// LightingSourceTint (one cell's accumulated lamp tint).
struct LampTint
{
    float red = 0.0f;
    float green = 0.0f;
    float blue = 0.0f;
    float ambient = 0.0f;
    // Sum of the per-light falloff weights, so the colour cast can be applied in
    // relative form: a neutral Light*Tint of 1.0 contributes nothing, which is
    // what FA2sp's additive form gets wrong for the AmbientLight houses.
    float effectSum = 0.0f;
};

// One light-emitting building as CalculateMapLamps sees it.
struct LampSource
{
    float centerX = 0.0f;
    float centerY = 0.0f;
    int lightVisibility = 5000;
    float lightIntensity = 0.0f;
    float lightRedTint = 1.0f;
    float lightGreenTint = 1.0f;
    float lightBlueTint = 1.0f;
};

class PaletteManager
{
public:
    // `lightingMode` is CFinalSunDlgExt::CurrentLighting: 31000 none (unused,
    // 31001 normal, 31002 lightning storm, 31003 dominator).  The FA2sp
    // renderer dialog's Normal/LightningStorm/Dominator options call
    // setLighting() with exactly these values.
    PaletteManager(const Lighting& lighting, const ObjectRules& rules, int lightingMode);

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
    // Map-lamp application mode (FA2sp leaves CellDataExts[].Lighting zero
    // unless CalculateMapLamps ran for the current lighting mode, so the
    // reference exports can be lamp-free):
    //   0 = off (default), 1 = full tint, 2 = ambient half-strength, no RGB tint.
    void SetLampMode(int mode) { lampMode_ = mode; }
    int LampMode() const { return lampMode_; }
    LampTint ApplyLamp(int x, int y) const;

    // LightingSourceTint::CalculateMapLamps. Fills one LampTint per cell of the
    // wph x wph grid; cells outside the map diamond stay zero.
    static void CalculateMapLamps(const std::vector<LampSource>& sources, int width, int height, int wph,
                                  int lightingMode, std::vector<LampTint>& out);

    // PaletteCache::GetOrCreate - exposed so the self test can check it.
    const Palette* GetOrCreate(const Palette* origin, const Bgr* remapped, float rMult, float gMult,
                               float bMult, float ambient, bool isObject, uint8_t r, uint8_t g, uint8_t b);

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

    // AdjustLighting: computes the ambient multiplier and the RGB multipliers.
    struct Mults
    {
        float red = 1.0f;
        float green = 1.0f;
        float blue = 1.0f;
        float ambient = 1.0f;
    };
    Mults AdjustLighting(CellLocation location, bool tint, int extraLightType) const;

    const Palette* Lookup(const Palette* origin, const Bgr& color, bool remap, const Mults& mults,
                          bool isObject);

    Lighting lighting_;
    ObjectRules rules_;
    int lightingMode_ = 31001;

    std::unordered_map<Key, std::unique_ptr<Palette>, KeyHash> cache_;
    std::unordered_map<uint32_t, std::array<Bgr, 16>> remapCache_;

    std::vector<LampTint> lamps_;
    int lampWph_ = 0;
    int lampMode_ = 0;
};

// Compatibility aliases used by the draw code.
using LightingSourceTint = LampTint;

}   // namespace mrender
