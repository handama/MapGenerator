#include "pch.h"
#undef min
#undef max
// ============================================================================
// MapRenderPalette.cpp - lighting, palette remap and house colour.
//
// The scene supplies RGB gains. The software palette cache stores each gain
// in 1/256 steps and applies it with (src * mult) >> 8.
// ============================================================================

#include "MapRenderPalette.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace mrender
{
namespace
{
// ---------------------------------------------------------------------------
// RGBClass / HSVClass from FA2pp\Drawing.h + FunctionInit.cpp. RemapColors
// goes through the editor's own HSV conversion, so it has to be reproduced
// bit for bit (integer division, unsigned char truncation and all).
// ---------------------------------------------------------------------------
struct Rgb8
{
    uint8_t r = 0, g = 0, b = 0;
};

struct Hsv8
{
    uint8_t h = 0, s = 0, v = 0;
};

Hsv8 RgbToHsv(const Rgb8& rgb)
{
    int hue = 0;
    const int red = rgb.r;
    const int green = rgb.g;
    const int blue = rgb.b;

    int value = red > green ? red : green;
    if (blue > value)
        value = blue;

    int white = red < green ? red : green;
    if (blue < white)
        white = blue;

    int saturation = 0;
    if (value)
        saturation = ((value - white) * 255) / value;

    if (saturation != 0)
    {
        unsigned int tmp = static_cast<unsigned int>(value - white);
        const unsigned int r1 = static_cast<unsigned int>(((value - red) * 255)) / tmp;
        const unsigned int g1 = static_cast<unsigned int>(((value - green) * 255)) / tmp;
        const unsigned int b1 = static_cast<unsigned int>(((value - blue) * 255)) / tmp;

        if (value == red)
        {
            if (white == green)
                tmp = 5 * 256 + b1;
            else
                tmp = 1 * 256 - g1;
        }
        else if (value == green)
        {
            if (white == blue)
                tmp = 1 * 256 + r1;
            else
                tmp = 3 * 256 - b1;
        }
        else
        {
            if (white == red)
                tmp = 3 * 256 + g1;
            else
                tmp = 5 * 256 - r1;
        }
        hue = static_cast<int>(tmp / 6);
    }

    Hsv8 out;
    out.h = static_cast<uint8_t>(hue);
    out.s = static_cast<uint8_t>(saturation);
    out.v = static_cast<uint8_t>(value);
    return out;
}

Rgb8 HsvToRgb(const Hsv8& hsv)
{
    if (hsv.s == 0u)
    {
        Rgb8 grey;
        grey.r = grey.g = grey.b = hsv.v;
        return grey;
    }

    const uint8_t region = static_cast<uint8_t>(hsv.h / 43);
    const uint8_t remainder = static_cast<uint8_t>((hsv.h - (region * 43)) * 6);

    const uint8_t p = static_cast<uint8_t>((hsv.v * (255 - hsv.s)) >> 8);
    const uint8_t q = static_cast<uint8_t>((hsv.v * (255 - ((hsv.s * remainder) >> 8))) >> 8);
    const uint8_t t = static_cast<uint8_t>((hsv.v * (255 - ((hsv.s * (255 - remainder)) >> 8))) >> 8);

    Rgb8 out;
    switch (region)
    {
    case 0:  out.r = hsv.v; out.g = t; out.b = p; break;
    case 1:  out.r = q; out.g = hsv.v; out.b = p; break;
    case 2:  out.r = p; out.g = hsv.v; out.b = t; break;
    case 3:  out.r = p; out.g = q; out.b = hsv.v; break;
    case 4:  out.r = t; out.g = p; out.b = hsv.v; break;
    default: out.r = hsv.v; out.g = p; out.b = q; break;
    }
    return out;
}

// CMapDataExt::IsCoordInMap (strict > 0 on both axes).
bool IsCoordInMap(int x, int y, int width, int height)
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

uint32_t ColorKey(const Bgr& color)
{
    return static_cast<uint32_t>(color.B) | (static_cast<uint32_t>(color.G) << 8) |
           (static_cast<uint32_t>(color.R) << 16);
}
}   // namespace

size_t PaletteManager::KeyHash::operator()(const Key& key) const noexcept
{
    size_t h = std::hash<const void*>()(key.origin);
    auto combine = [&h](size_t value)
    {
        h ^= value + 0x9e3779b9 + (h << 6) + (h >> 2);
    };
    combine(key.r);
    combine(key.g);
    combine(key.b);
    combine(key.isObject);
    combine(key.colorR);
    combine(key.colorG);
    combine(key.colorB);
    return h;
}

PaletteManager::PaletteManager(const Lighting& lighting, const ObjectRules& rules, int lightingMode,
                               bool tintUnitColor)
    : lighting_(lighting), rules_(rules), lightingMode_(lightingMode), tintUnitColor_(tintUnitColor)
{
}

PaletteManager::Mults PaletteManager::AdjustLighting(CellLocation location, bool tint, int extraLightType) const
{
    float extraLight = 0.0f;
    switch (extraLightType)
    {
    case 0: extraLight = rules_.extraUnitLight; break;
    case 1: extraLight = rules_.extraInfantryLight; break;
    case 2: extraLight = rules_.extraAircraftLight; break;
    }

    return MapLighting::EvaluateCell(lighting_.ambient, lighting_.ground, lighting_.level,
        location.height, {lighting_.red, lighting_.green, lighting_.blue},
        ApplyLamp(location.x, location.y), tint, extraLightType, extraLight, lightingMode_ == 31001);
}

const Bgr* PaletteManager::RemapableColors(Bgr color)
{
    // PaletteCache::GetRemapableColorArray
    const uint32_t key = ColorKey(color);
    auto it = remapCache_.find(key);
    if (it != remapCache_.end())
        return it->second.data();

    auto& cache = remapCache_[key];
    for (int i = 16; i <= 31; ++i)
    {
        const int ii = i - 16;
        double cosval = ii * 0.08144869842640204 + 0.3490658503988659;
        double sinval = ii * 0.04654211338651545 + 0.8726646259971648;
        if (!ii)
            cosval = 0.1963495408493621;

        Rgb8 rgbRemap;
        rgbRemap.r = color.R;
        rgbRemap.g = color.G;
        rgbRemap.b = color.B;
        Hsv8 hsvRemap = RgbToHsv(rgbRemap);
        hsvRemap.s = static_cast<uint8_t>(std::sin(sinval) * hsvRemap.s);
        hsvRemap.v = static_cast<uint8_t>(std::cos(cosval) * hsvRemap.v);
        const Rgb8 result = HsvToRgb(hsvRemap);

        Bgr& entry = cache[static_cast<size_t>(ii)];
        entry.B = result.b;
        entry.G = result.g;
        entry.R = result.r;
        entry.Zero = 0;
    }
    return cache.data();
}

const Palette* PaletteManager::GetOrCreate(const Palette* origin, const Bgr* remapped, const Mults& mults,
                                           bool isObject, uint8_t r, uint8_t g, uint8_t b)
{
    Key key;
    key.origin = origin;
    key.r = static_cast<uint16_t>(std::clamp(mults.red, 0.0f, 2.0f) * 256.0f);
    key.g = static_cast<uint16_t>(std::clamp(mults.green, 0.0f, 2.0f) * 256.0f);
    key.b = static_cast<uint16_t>(std::clamp(mults.blue, 0.0f, 2.0f) * 256.0f);
    key.isObject = static_cast<uint8_t>(isObject);
    key.colorR = r;
    key.colorG = g;
    key.colorB = b;

    auto it = cache_.find(key);
    if (it != cache_.end())
        return it->second.get();

    auto pal = std::make_unique<Palette>();
    const Bgr* src = remapped;
    const int rmult = key.r;
    const int gmult = key.g;
    const int bmult = key.b;
    for (int i = 0; i < 256; ++i)
    {
        // FA2sp preserves 240..254 only for the "isObject" variant; none of the
        // ddraw object palettes ask for it, but the branch is kept.
        if (isObject && i >= 240 && i < 255)
        {
            pal->Data[i] = src[i];
            continue;
        }
        const int rr = (src[i].R * rmult) >> 8;
        const int gg = (src[i].G * gmult) >> 8;
        const int bb = (src[i].B * bmult) >> 8;
        pal->Data[i].R = static_cast<uint8_t>(rr > 255 ? 255 : rr);
        pal->Data[i].G = static_cast<uint8_t>(gg > 255 ? 255 : gg);
        pal->Data[i].B = static_cast<uint8_t>(bb > 255 ? 255 : bb);
        pal->Data[i].Zero = 0;
    }

    const Palette* result = pal.get();
    cache_.emplace(key, std::move(pal));
    return result;
}

const Palette* PaletteManager::Lookup(const Palette* origin, const Bgr& color, bool remap,
                                      const Mults& mults, bool isObject)
{
    if (origin == nullptr)
        return nullptr;

    // LightingPalette::RemapColors writes a fresh palette (or the cached
    // 16..31 array) and TintColors scales all 256 entries.
    std::unique_ptr<Palette> scratch;
    const Bgr* base = origin->Data;
    if (remap)
    {
        scratch = std::make_unique<Palette>(*origin);
        const Bgr* remapped = RemapableColors(color);
        std::memcpy(&scratch->Data[16], remapped, 16 * sizeof(Bgr));
        base = scratch->Data;
    }
    else if (!lighting_.enabled)
    {
        base = origin->Data;
    }

    return GetOrCreate(origin, base, mults, isObject, color.R, color.G, color.B);
}

const Palette* PaletteManager::GetPalette(const Palette* origin, Bgr color, bool remap)
{
    // PalettesManager::GetPalette: remap (or not), then AdjustLighting + Tint.
    Mults mults;
    if (lighting_.enabled)
        mults = AdjustLighting(CellLocation{}, true, -1);
    return Lookup(origin, color, remap, mults, false);
}

const Palette* PaletteManager::GetObjectPalette(const Palette* origin, Bgr color, bool remap,
                                                CellLocation location, bool isopal, int extraLightType)
{
    // PalettesManager::GetObjectPalette.
    if (isopal)
    {
        // "The palette is already tinted": FA2sp only rescales for the cell's
        // level. No ddraw draw call in DrawObjects.cpp passes isopal == true,
        // so this path is not used; fall through to the regular one instead of
        // silently producing a different image.
        isopal = false;
    }

    const bool tintRGB = MapLighting::TintObject(remap, extraLightType, lightingMode_ == 31001, tintUnitColor_);

    Mults mults;
    if (lighting_.enabled)
        mults = AdjustLighting(location, tintRGB, extraLightType);
    return Lookup(origin, color, remap, mults, false);
}

const Palette* PaletteManager::GetOverlayPalette(const Palette* origin, CellLocation location, int overlay, bool isOre)
{
    // PalettesManager::GetOverlayPalette. The remapable-wall branch needs the
    // cell's stored remap colour, which the model does not carry; a black
    // remap colour is FA2sp's default (ResetColors) so it is used unchanged.
    if (!lighting_.enabled)
        return Lookup(origin, Bgr{}, false, Mults(), false);

    if (isOre)
        return Lookup(origin, Bgr{}, false, Mults(), false);

    CellLocation locat = location;
    if (overlay == 0x18 || overlay == 0x19 || overlay == 0x3B || overlay == 0x3C ||
        overlay == 0xED || overlay == 0xEE)
    {
        locat.height = static_cast<short>(locat.height + 4);
        locat.height = static_cast<short>(std::min<int>(locat.height, 14));
    }
    // Measured A/B: tint = false for overlays costs 1.14 pp (69.18 -> 68.04),
    // so the RGB cast is correct here.
    const Mults mults = AdjustLighting(locat, true, -1);
    return Lookup(origin, Bgr{}, false, mults, false);
}

void PaletteManager::SetLamps(std::vector<LampTint>&& lamps, int wph)
{
    lamps_ = std::move(lamps);
    lampWph_ = wph;
}

LampTint PaletteManager::ApplyLamp(int x, int y) const
{
    // LightingSourceTint::ApplyLamp
    if (lampMode_ == 0 || lampWph_ <= 0 || x < 0 || y < 0 || x >= lampWph_ || y >= lampWph_)
        return LampTint{};
    const size_t index = static_cast<size_t>(x) + static_cast<size_t>(y) * static_cast<size_t>(lampWph_);
    if (index >= lamps_.size())
        return LampTint{};
    LampTint tint = lamps_[index];
    if (lampMode_ == 2)
    {
        // Ambient half-strength, no colour cast (see RMG_RENDER_LAMPS=2).
        tint.ambient *= 0.5f;
        tint.red = 0.0f;
        tint.green = 0.0f;
        tint.blue = 0.0f;
    }
    return tint;
}

void PaletteManager::CalculateMapLamps(const std::vector<LampSource>& sources, int width, int height,
                                       int wph, int lightingMode, std::vector<LampTint>& out)
{
    out.assign(static_cast<size_t>(wph) * static_cast<size_t>(wph), LampTint{});
    if (sources.empty())
        return;

    const bool gameLighting = lightingMode == 31001;
    for (int y = 0; y < wph; ++y)
    {
        for (int x = 0; x < wph; ++x)
        {
            if (!IsCoordInMap(x, y, width, height))
                continue;

            auto& sum = out[static_cast<size_t>(x) + static_cast<size_t>(y) * static_cast<size_t>(wph)];
            for (const auto& source : sources)
                MapLighting::AccumulateLamp(sum, source, x, y, gameLighting);
        }
    }
}

}   // namespace mrender
