#pragma once

namespace MapGenBridgeTiles
{
    constexpr int WoodHighX = 237;
    constexpr int WoodHighY = 238;
    constexpr int PavedHighX = 24;
    constexpr int PavedHighY = 25;
    constexpr int PavedLowShift = 131;
    constexpr int LowMaximumWater = 16;
    constexpr int ApproachRows(bool paved) { return paved ? 3 : 1; }
    constexpr int PavedPierOffset(bool alongX) { return alongX ? 6 : 11; }
    constexpr bool PavedPier(int offset) { return offset == PavedPierOffset(true) || offset == PavedPierOffset(false); }

    // A wet head has low frames across the channel and at the two outside
    // corners of its middle row. The TMP marks them as rock, but all of
    // these frames retain the water surface at the foot of the wall.
    constexpr bool WetHeadChannelFrame(int slot, int x, int y, int height)
    {
        return height == 0 && ((slot == 2 && x >= 1) || (slot == 5 && y >= 1));
    }

    constexpr bool PavedLow(int overlay) { return overlay >= 205 && overlay <= 232; }
    constexpr bool Low(int overlay) { return (overlay >= 74 && overlay <= 101) || PavedLow(overlay); }
    constexpr int WoodLow(int overlay) { return PavedLow(overlay) ? overlay - PavedLowShift : overlay; }
    constexpr int LowEnd(int overlay)
    {
        const int slot = WoodLow(overlay);
        return slot == 92 || slot == 94 || slot == 96 || slot == 98 ? slot : -1;
    }
    constexpr int LowOverlay(bool alongX, int start, int station, int length, bool paved = false)
    {
        const int slot = station == 0 ? (alongX ? 94 : 96) : station == length ? (alongX ? 92 : 98)
            : (alongX ? 74 : 83) + (start + station + 64) % 4;
        return slot + (paved ? PavedLowShift : 0);
    }
    constexpr bool HighX(int overlay) { return overlay == WoodHighX || overlay == PavedHighX; }
    constexpr bool HighY(int overlay) { return overlay == WoodHighY || overlay == PavedHighY; }
    constexpr bool High(int overlay) { return HighX(overlay) || HighY(overlay); }
    constexpr bool PavedHigh(int overlay) { return overlay == PavedHighX || overlay == PavedHighY; }

    template<class OverlayAt>
    bool UnderHighDeck(int x, int y, const OverlayAt& overlayAt)
    {
        // Only the center of a three-lane span carries an overlay.
        for (int lane = -1; lane <= 1; ++lane)
            if (HighX(overlayAt(x,y+lane)) || HighY(overlayAt(x+lane,y))) return true;
        return false;
    }

    constexpr int ToPaved(int overlay)
    {
        if (Low(overlay)) return WoodLow(overlay) + PavedLowShift;
        if (HighX(overlay)) return PavedHighX;
        if (HighY(overlay)) return PavedHighY;
        return overlay;
    }
}
