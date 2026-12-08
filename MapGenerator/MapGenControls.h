#pragma once

#include <algorithm>
#include <cmath>

namespace MapGenControls
{
    constexpr int DefaultStartingArea = 400;
    constexpr int DefaultSurfaceDensity = 50;
    constexpr int DefaultWetness = 50;
    constexpr int DefaultTerrainWavePercent = 50;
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
    inline int StartingPlotGrowRadius(int area) { return static_cast<int>(std::ceil(std::sqrt(area)*.68)); }
    inline int StartingPlotTemplateRadius(int area) { return static_cast<int>(std::ceil(std::sqrt(area)))+1; }
    constexpr double StartingPlotCenterTolerance = .30;
    inline double StartingPlotCenterOffsetBound(int area)
    {
        // The fixed templates rank cells symmetrically around the center.
        // Only the last tied ring can leave unpaired cells. Its quadratic
        // score has at most two solutions per column, of which at most one
        // per opposing pair contributes to the center shift.
        const int radius = StartingPlotTemplateRadius(area);
        const double templateBound = (2*radius+2)*std::sqrt(2.0)*(radius+.5)/area;
        return (std::max)(templateBound,StartingPlotGrowRadius(area)*StartingPlotCenterTolerance);
    }
    constexpr int StartingIslandExits(int crestArea)
    {
        const int extra = (crestArea-500)/275;
        return 2+(extra < 0 ? 0 : extra > 6 ? 6 : extra);
    }
    constexpr int Percent(int value) { return value<0?0:value>100?100:value; }
    // The midpoint preserves the reference contour and its seeded jitter.
    // The nominal gain bounds native fitting. The displacement of the
    // earlier landform shoulders is controlled before cells are reserved.
    struct WaveRange {
        static constexpr double MaxDetail = 1.30;
        double base;
        double spread;
        double detail = 0.; // Signed variation from the reference style, -1..1.30.
        constexpr WaveRange(double fixed = 1.) : base(fixed), spread(0.) {}
        constexpr WaveRange(int percent, double floor)
            : base(floor + (1. - floor) * DisplacementPercent(percent) / 100.),
              spread((1. - floor) * DisplacementPercent(percent) / 500.),
              detail(StyleDetail(percent)) {}
        constexpr double Sample(double unit) const {
            return (std::min)(1., base + (2. * unit - 1.) * spread);
        }

        constexpr double ShoulderDisplacement(double activity) const {
            if (detail <= 0.) return 1.+.82*detail;
            // Fade between long calm reaches and deeper bays or shoulders.
            // Even the highest setting leaves low-activity reaches close to
            // the original contour. The grain is independent of this scale.
            const double t=std::clamp((activity-.18)/.56,0.,1.);
            return 1.+2.40*detail*t*t*(3.-2.*t);
        }

    private:
        static constexpr int DisplacementPercent(int percent) { return Percent(2*Percent(percent)); }
        static constexpr double StyleDetail(int percent) {
            // Scale the extra detail above the approved midpoint. The low
            // range retains the same progression toward quieter contours.
            const double detail = (Percent(percent)-DefaultTerrainWavePercent) / 50.;
            return detail>0. ? MaxDetail*detail : detail;
        }
    };

    inline int TerrainWavePeriod(int cells, double gain)
    {
        return static_cast<int>(std::lround(cells / (std::max)(gain, .05)));
    }
    inline double PavementChance(int density)
    {
        const int value = Percent(density);
        return value == 100 ? 1.0 : std::log1p(.09 * value) / std::log(10.0);
    }
    constexpr bool NarrowRivers(int value) { return value > 0 && value < 40; }
    constexpr bool WideRiver(int width) { return width > 7; }
    inline double RiverTributaryShare(int reach) { return std::clamp((reach - 144) * .002, 0.0, .23); }
    constexpr bool AllowsWaterfalls(int cliffDensity) { return cliffDensity >= 20; }
    constexpr int WaterfallBankClearance = 3;
    // Minimum distance along the native cliff between distinct ramp openings.
    constexpr int MinAdjacentCliffRampSpacing = 10;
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
