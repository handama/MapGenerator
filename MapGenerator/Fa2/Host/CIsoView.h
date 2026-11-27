#pragma once
// ============================================================================
// Fa2\Host\CIsoView.h - host replacement for the FinalAlert SDK header
// <CIsoView.h>.
//
// The copied FA2sp sources reference only a handful of editor symbols from the
// isometric view: the DDBoundary struct, CIsoView's flat screen projection and
// the CIsoViewExt render-mode statics.  They are declared here with the same
// names and re-implemented against the port's own scene (the DX-only members
// keep their signatures so the copied declarations still parse; their bodies
// are not needed because the port draws into a software framebuffer).
// ============================================================================

#include <cstdint>
#include <set>
#include <string>

#include "Host/FString.h"

// Body.h (CIsoView) declares this one; Blit/DrawObjects pass it around.
struct DDBoundary
{
    unsigned dwWidth = 0;
    unsigned dwHeight = 0;
    long dpitch = 0;
};

// One visible cell as the draw loop iterates it (CIsoView keeps this per cell).
struct CellInfo
{
    int X = 0;
    int Y = 0;
    int Height = 0;
    unsigned char RotationAdjust = 0;
    bool aroundRedrawCell = false;
};

class CIsoView
{
public:
    // CIsoView::MapCoord2ScreenCoord_Flat (Body.cpp): the flat iso projection
    // the crop maths and ScreenX() in MapRenderDraw.cpp both use.
    static void MapCoord2ScreenCoord(int x, int y, int& screenX, int& screenY, int wph = 0)
    {
        screenX = 30 * (y + wph - x);
        screenY = 15 * (x + y);
    }
};

// ---------------------------------------------------------------------------
// CIsoViewExt - the render-mode statics the type layer reads.  FA2sp keeps them
// as process-wide globals; the port owns one instance per render pass and sets
// them from RenderOptions before any object is loaded.
// ---------------------------------------------------------------------------
class CIsoViewExt
{
public:
    // RendererTypes.cpp:492 (OverlayType::IsVisibleInMapRendererOrNormal)
    static bool RenderingMap;
    // RendererTypes.cpp:494 - overlay IDs the map renderer must skip
    static std::set<FString> MapRendererIgnoreObjects;
    // Body.DrawObjects.cpp - draw the current visible-layer set only
    static bool RenderCurrentLayers;
    // Body.DrawObjects.cpp:2816 - "0x.." placeholder text for empty overlays
    static bool DisplayBridgeOverlay;
    // Body.DrawObjects.cpp:1005 - skip objects marked invisible in game
    static bool RenderInvisibleInGame;
    // Body.DrawObjects.cpp:1290 - emphasise ore
    static bool RenderEmphasizeOres;
    // Body.DrawObjects.cpp - objective/starting-position markers
    static bool RenderMarkStartings;
    // The DX-only entry points keep their signatures (the copied headers
    // declare them); the software renderer does not call them.
    static void DirectXDraw(int, int, void*);
};
