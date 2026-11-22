#pragma once

namespace MapGenControls
{
    constexpr int Percent(int value) { return value<0?0:value>100?100:value; }
    constexpr bool NarrowRivers(int value) { return value > 0 && value < 40; }
    constexpr bool WideRiver(int width) { return width > 7; }
    constexpr int WaterfallBankClearance = 3;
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
