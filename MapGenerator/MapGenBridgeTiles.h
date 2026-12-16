#pragma once

namespace MapGenBridgeTiles
{
    constexpr int WoodHighX = 237;
    constexpr int WoodHighY = 238;
    constexpr int PavedHighX = 24;
    constexpr int PavedHighY = 25;
    constexpr int PavedLowShift = 131;
    constexpr int LowMaximumWater = 16;
    constexpr int HighDeckObjectOffset = 2;
    // Native contact depth on the bank, indexed by material (wood, paved).
    constexpr int HighApproachDepth[] = { 1, 3 };
    constexpr int ApproachRows(bool paved) { return HighApproachDepth[paved]; }
    constexpr int PavedPierOffset(bool alongX) { return alongX ? 6 : 11; }
    constexpr bool PavedPier(int offset) { return offset == PavedPierOffset(true) || offset == PavedPierOffset(false); }
    // Ovrps10/15 are the isolated damaged supports visible beyond a break.
    constexpr int BrokenPavedPierOffset(bool alongX) { return alongX ? 9 : 14; }
    constexpr bool BrokenPavedPier(int offset, bool alongX)
    {
        return offset == BrokenPavedPierOffset(alongX) || offset == BrokenPavedPierOffset(alongX)+1;
    }
    // Native single-damage Ovrps08/09 and Ovrps13/14. Return the
    // direction from the raised pier row towards its intact deck.
    constexpr int PavedPierIntactSide(int offset, bool alongX)
    {
        const int base = PavedPierOffset(alongX);
        return offset == base+1 ? 1 : offset == base+2 ? -1 : 0;
    }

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
    constexpr bool LowGap(int overlay) { return WoodLow(overlay) == 100 || WoodLow(overlay) == 101; }
    constexpr bool LowAlongX(int overlay)
    {
        const int slot = WoodLow(overlay);
        return slot < 83 || (slot >= 92 && slot <= 95) || slot == 100;
    }
    constexpr bool IntactLowDeck(int overlay, bool alongX, bool paved)
    {
        const int first = (alongX ? 74 : 83) + (paved ? PavedLowShift : 0);
        return overlay >= first && overlay < first + 4;
    }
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
    constexpr int HighOverlay(bool alongX, bool paved)
    {
        return paved ? (alongX ? PavedHighX : PavedHighY) : (alongX ? WoodHighX : WoodHighY);
    }
    constexpr int IntactHighFrame(bool alongX) { return alongX ? 0 : 9; }

    struct DamageArt { int nearEnd, middle, farEnd; };

    // Native overlay IDs and frames, in increasing map X or Y order.
    constexpr DamageArt LowDamage(bool alongX, bool paved, bool broken)
    {
        const auto art = alongX ? (broken ? DamageArt{82, 100, 81} : DamageArt{79, 80, 78})
                                : (broken ? DamageArt{90, 101, 91} : DamageArt{87, 89, 88});
        const int shift = paved ? PavedLowShift : 0;
        return {art.nearEnd + shift, art.middle + shift, art.farEnd + shift};
    }
    constexpr int LowDamageFrame(int overlay, int lane)
    {
        // The outermost lane reuses frame zero on the two transitions and
        // on the damaged deck. A collapsed row still has three distinct frames.
        return lane == 1 && !LowGap(overlay) ? 0 : lane + 1;
    }
    constexpr DamageArt HighDamage(bool alongX, bool broken)
    {
        return alongX ? (broken ? DamageArt{8, -1, 7} : DamageArt{5, 6, 4})
                      : (broken ? DamageArt{16, -1, 17} : DamageArt{13, 15, 14});
    }

    template<class OverlayAt>
    bool UnderHighDeck(int x, int y, const OverlayAt& overlayAt)
    {
        // Only the center of a three-lane span carries an overlay.
        for (int lane = -1; lane <= 1; ++lane)
            if (HighX(overlayAt(x,y+lane)) || HighY(overlayAt(x+lane,y))) return true;
        return false;
    }

    template<class OverlayAt>
    bool HighDeckObjectClearance(int x, int y, const OverlayAt& overlayAt)
    {
        return High(overlayAt(x + HighDeckObjectOffset, y + HighDeckObjectOffset))
            || UnderHighDeck(x, y, overlayAt);
    }

    constexpr int ToPaved(int overlay)
    {
        if (Low(overlay)) return WoodLow(overlay) + PavedLowShift;
        if (HighX(overlay)) return PavedHighX;
        if (HighY(overlay)) return PavedHighY;
        return overlay;
    }
}
