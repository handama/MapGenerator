#include "pch.h"
#undef min
#undef max
// ============================================================================
// MapRenderPalette.cpp - lighting, palette remap and house colour.
//
// Port of FA2sp\Miscs\Palettes.cpp for the software drawing path. The
// quantisations (mult = int(clamp(...) * 256), dst = (src * mult) >> 8) are what
// makes the output match the editor pixel for pixel, so they are kept verbatim.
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

PaletteManager::PaletteManager(const Lighting& lighting, const ObjectRules& rules, int lightingMode)
    : lighting_(lighting), rules_(rules), lightingMode_(lightingMode)
{
}

PaletteManager::Mults PaletteManager::AdjustLighting(CellLocation location, bool tint, int extraLightType) const
{
    // LightingPalette::AdjustLighting
    const LampTint lamp = ApplyLamp(location.x, location.y);
    Mults out;
    if (extraLightType != 6)
        out.ambient = lighting_.ambient + lamp.ambient - lighting_.ground + lighting_.level * location.height;
    else
        out.ambient = lighting_.ambient - lighting_.ground + lighting_.level * location.height;

    if (extraLightType == 0)
        out.ambient += rules_.extraUnitLight;
    else if (extraLightType == 1)
        out.ambient += rules_.extraInfantryLight;
    else if (extraLightType == 2)
        out.ambient += rules_.extraAircraftLight;

    // Diagnostic: RMG_RENDER_AMBIENT_BIAS adds a constant to the ambient so the
    // global brightness can be swept against the reference without rebuilding.
    if (const char* bias = std::getenv("RMG_RENDER_AMBIENT_BIAS"))
        out.ambient += static_cast<float>(std::atof(bias));

    if (tint)
    {
        if (extraLightType >= 0 && extraLightType != 4)
        {
            // Lamps do not tint unit / infantry / aircraft / building RGB.
            out.red = lighting_.red;
            out.green = lighting_.green;
            out.blue = lighting_.blue;
        }
        else
        {
            // Lamp colour enters in relative form: a neutral Light*Tint of 1.0
            // contributes nothing, so only the ambient term lights the cell.
            out.red = lighting_.red + lamp.red;
            out.green = lighting_.green + lamp.green;
            out.blue = lighting_.blue + lamp.blue;
        }
    }
    else
    {
        out.red = 1.0f;
        out.green = 1.0f;
        out.blue = 1.0f;
    }
    return out;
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

const Palette* PaletteManager::GetOrCreate(const Palette* origin, const Bgr* remapped, float rMult,
                                           float gMult, float bMult, float ambient, bool isObject,
                                           uint8_t r, uint8_t g, uint8_t b)
{
    // PaletteCache::GetOrCreate. The key stores the quantised multipliers, so
    // two calls that look different but quantise the same share one palette.
    const float rf = std::clamp(rMult * ambient, 0.0f, 2.0f);
    const float gf = std::clamp(gMult * ambient, 0.0f, 2.0f);
    const float bf = std::clamp(bMult * ambient, 0.0f, 2.0f);

    Key key;
    key.origin = origin;
    key.r = static_cast<uint16_t>(rf * 256.0f);
    key.g = static_cast<uint16_t>(gf * 256.0f);
    key.b = static_cast<uint16_t>(bf * 256.0f);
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

    return GetOrCreate(origin, base, mults.red, mults.green, mults.blue, mults.ambient, isObject,
                       color.R, color.G, color.B);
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

    bool tintRGB = true;
    // Normal lighting does not tint unit RGB.
    if (remap && lightingMode_ == 31001 && extraLightType != 4)
        tintRGB = false;
    else if (lightingMode_ == 31001 && extraLightType == 5)
        tintRGB = false;
    else if (extraLightType == 6)
        tintRGB = false;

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
    // LightingSourceTint::CalculateMapLamps
    constexpr float TOLERANCE = 0.001f;
    (void)TOLERANCE;

    out.assign(static_cast<size_t>(wph) * static_cast<size_t>(wph), LampTint{});

    for (int x = 0; x < wph; ++x)
    {
        for (int y = 0; y < wph; ++y)
        {
            if (!IsCoordInMap(x, y, width, height))
                continue;
            LampTint& ret = out[static_cast<size_t>(x) + static_cast<size_t>(y) * static_cast<size_t>(wph)];
            ret.red = 0.0f;
            ret.green = 0.0f;
            ret.blue = 0.0f;
            ret.ambient = 0.0f;
            ret.effectSum = 0.0f;

            for (const LampSource& ls : sources)
            {
                const float sqX = (x - ls.centerX) * (x - ls.centerX);
                const float sqY = (y - ls.centerY) * (y - ls.centerY);
                const float distanceSquare = sqX + sqY;

                if ((0 < ls.lightVisibility) &&
                    (distanceSquare * 65536 < static_cast<float>(ls.lightVisibility) * ls.lightVisibility))
                {
                    const float distUnits = 256.0f * std::sqrt(distanceSquare);
                    const float lsEffect = (ls.lightVisibility > distUnits)
                                               ? (ls.lightVisibility - distUnits) / ls.lightVisibility
                                               : 0.0f;
                    switch (lightingMode)
                    {
                    case 31002:   // lightning storm: colour does not apply
                    case 31003:   // dominator: colour does not apply
                    {
                        float maxTint = 0.0f;
                        if (ls.lightRedTint > maxTint) maxTint = ls.lightRedTint;
                        if (ls.lightBlueTint > maxTint) maxTint = ls.lightBlueTint;
                        if (ls.lightGreenTint > maxTint) maxTint = ls.lightGreenTint;
                        ret.ambient += lsEffect * (maxTint * 0.5f + ls.lightIntensity);
                        break;
                    }
                    default:
                        ret.ambient += lsEffect * ls.lightIntensity;
                        ret.red += lsEffect * ls.lightRedTint;
                        ret.blue += lsEffect * ls.lightBlueTint;
                        ret.green += lsEffect * ls.lightGreenTint;
                        ret.effectSum += lsEffect;
                        break;
                    }
                }
            }
        }
    }
}

}   // namespace mrender
