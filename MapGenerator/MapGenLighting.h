#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <random>
#include <utility>

namespace MapGenLighting
{
    // Match the precision of the exported INI for the RGB sum and snow cap.
    inline constexpr int Scale = 1'000'000;
    inline constexpr int Ground = 0;

    enum TimeOfDay { Morning, Afternoon, Dusk, Night };

    struct Values
    {
        int red;
        int green;
        int blue;
        int level;
        int ambient;
    };

    inline TimeOfDay RollTimeOfDay(uint32_t mapSeed, uint32_t randomSeed)
    {
        std::seed_seq seed{mapSeed, randomSeed, uint32_t{0x74696D65}};
        std::mt19937 rng(seed);
        const int roll = std::uniform_int_distribution<int>(0, 99)(rng);
        if (roll < 10)
            return Night;
        if (roll < 30)
            return Morning;
        if (roll < 50)
            return Dusk;
        return Afternoon;
    }

    inline std::optional<Values> Generate(uint32_t mapSeed, uint32_t randomSeed,
                                          int timeOfDay, bool snow, int highestHeight)
    {
        // Independent of both the terrain sequence and the time-of-day roll.
        std::seed_seq seed{mapSeed, randomSeed, uint32_t{0x6C697465}};
        std::mt19937 rng(seed);
        const auto draw = [&rng](int min, int max) {
            return std::uniform_int_distribution<int>(min, max)(rng);
        };

        static constexpr std::pair<int, int> ambientRanges[] = {
            {500'000, 800'000}, // morning
            {800'000, 1'000'000}, // afternoon
            {500'000, 800'000}, // dusk
            {300'000, 450'000}, // night
        };
        constexpr int minLevel = 5'000;
        const int time = std::clamp(timeOfDay, 0, 3);
        auto [minAmbient, maxAmbient] = ambientRanges[time];
        if (snow)
        {
            // Leave enough brightness headroom to use the minimum Level.
            maxAmbient = (std::min)(maxAmbient, Scale + Ground - minLevel * highestHeight);
            if (maxAmbient < minAmbient)
                return std::nullopt;
        }
        const int ambient = draw(minAmbient, maxAmbient);

        int maxLevel = snow ? 20'000 : 30'000;
        if (snow && highestHeight > 0)
            maxLevel = (std::min)(maxLevel, (Scale + Ground - ambient) / highestHeight);
        const int level = draw(minLevel, maxLevel);

        constexpr int minColor = 700'000;
        constexpr int maxColor = 1'150'000;
        std::array<int, 3> rgb;
        auto& [red, green, blue] = rgb;
        do
        {
            red = draw(minColor, maxColor);
            green = draw(minColor, maxColor);
            blue = 3 * Scale - red - green;
        } while (blue < minColor || blue > maxColor);

        if (time == Morning)
            std::sort(rgb.begin(), rgb.end());
        else if (time == Dusk)
            std::sort(rgb.rbegin(), rgb.rend());

        return Values{red, green, blue, level, ambient};
    }
}
