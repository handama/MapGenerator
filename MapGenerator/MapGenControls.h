#pragma once

namespace MapGenControls
{
    constexpr int DefaultStartingArea = 400;
    constexpr int MinimumStartingArea = 36;
    constexpr int MaximumPlayers = 8;
    enum class StartDistribution { Random, Spread, Teams, Pairs };
    constexpr StartDistribution StartingDistribution(int players, unsigned roll)
    {
        if (players == 6 || players == 8) {
            if (roll < 25) return StartDistribution::Spread;
            if (roll < 50) return StartDistribution::Teams;
            if (roll < 75) return StartDistribution::Pairs;
            return StartDistribution::Random;
        }
        const unsigned spread = players == 2 || players == 3 ? 70
            : players == 5 || players == 7 ? 60
            : players == 4 ? 35 : 0;
        if (roll < spread) return StartDistribution::Spread;
        if (players == 4 && roll < 70) return StartDistribution::Teams;
        return StartDistribution::Random;
    }
    constexpr int StartingTeamCount(StartDistribution layout, int players)
    {
        if (layout == StartDistribution::Teams) return 2;
        if (layout == StartDistribution::Pairs) return players / 2;
        return 0;
    }
    constexpr double SpreadDistance(int players) { return players == 2 ? .5 : .4; }
    constexpr int StartingCrestArea(int area) { return area + (area+4)/5; }
    constexpr int StartingIslandExits(int crestArea)
    {
        const int extra = (crestArea-500)/275;
        return 2+(extra < 0 ? 0 : extra > 6 ? 6 : extra);
    }
    constexpr int Percent(int value) { return value<0?0:value>100?100:value; }
    constexpr bool NarrowRivers(int value) { return value > 0 && value < 40; }
    constexpr bool WideRiver(int width) { return width > 7; }
    constexpr bool AllowsWaterfalls(int cliffDensity) { return cliffDensity >= 20; }
    constexpr int WaterfallBankClearance = 3;
    constexpr int ElevatedHighwayMinimumSaving = 10;
    constexpr double WaterFraction(int value)
    {
        const double t=(Percent(value)-60)/40.0;
        return Percent(value)<=60?Percent(value)/400.0:0.15+0.35*t;
    }
    constexpr double RoadGain(int value) { return Percent(value)/70.0; }
    constexpr int RoadQuota(int baseline,int value) { return (baseline*Percent(value)+35)/70; }
    constexpr double Vegetation(int value)
    {
        return Percent(value)<=50?Percent(value)*0.6:30.0+(Percent(value)-50)*1.4;
    }
    constexpr double SlopeGain(int value)
    {
        return Percent(value)<=50?Percent(value)*0.02:1.0+(Percent(value)-50)*0.01;
    }
    constexpr double SteepFraction(int value)
    {
        return Percent(value)<=50?Percent(value)*0.001:0.05+(Percent(value)-50)*0.0015;
    }
}
