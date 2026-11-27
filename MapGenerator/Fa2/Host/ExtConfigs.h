#pragma once
// ============================================================================
// Fa2\ExtConfigs.h - real definition of FA2sp's ExtConfigs for the headless
// port.  Every field the loading layer and the draw layer read is declared
// here with the FA2sp type; the values are NOT compile-time constants: they are
// loaded from FAData.ini [ExtConfigs] exactly the way FA2sp.cpp:368-430 does,
// The DirectX-only option `DirectXRendering` no longer exists: its branches are
// deleted outright in the port (no shells), only the ddraw/software path stays.
//
// Provenance for each default is noted next to the field.
// ============================================================================

#include <string>

#include "../../MapRenderIni.h"

class ExtConfigs
{
public:
    // ---- facings / tilts ---------------------------------------------------
    // FA2sp.cpp:374 ExtConfigs::ExtFacings = FAData GetBool("ExtConfigs","ExtFacings")
    static bool ExtFacings;
    // FA2sp.cpp:375 - 32 facings for SHPs when on (extended facings feature)
    static bool ExtTilts;
    // FA2sp.cpp:376 - terrain tilt frames (RampType2TiltType, RendererTypes.cpp:14)
    static bool ExtWaypoints;

    // ---- theatre / art naming ---------------------------------------------
    // FA2sp.cpp:421 UseStrictNewTheater (no fallback theatre letter search)
    static bool UseStrictNewTheater;
    // Hooks.INI.cpp - Ares-style NewTheater letter table when true, westwood otherwise
    static bool NewTheaterType;
    // FA2sp.cpp:415 ArtImageSwap: art section Image= is also used as the SHP stem
    // for infantry / vehicles / aircraft (CLoadingExt::GetInfantryFileID)
    static bool ArtImageSwap;

    // ---- in-game display switches used by the loaders ---------------------
    // FA2sp.cpp:408, default true
    static bool InGameDisplay_Shadow;
    // FA2sp.cpp - alpha (build-up) frames; default true
    static bool InGameDisplay_AlphaImage;
    // default true
    static bool InGameDisplay_Deploy;
    // default true
    static bool InGameDisplay_Water;
    // default true
    static bool InGameDisplay_Damage;
    // default true
    static bool InGameDisplay_Hover;
    // FA2sp.cpp:506, default false: rubble art of a building without LeaveRubble
    static bool HideNoRubbleBuilding;
    // default true: remap wall/tiberium overlays through the house colour
    static bool InGameDisplay_RemapableOverlay;

    // ---- loader limits ----------------------------------------------------
    // FA2sp.cpp:384-385, default 60 clamped to [1,256]: how many overlay data
    // frames LoadOverlay walks (pImageData[256] / pShadowData[256])
    static int OverlayDataLimit;

    // ---- unit image fallbacks --------------------------------------------
    // FA2sp.cpp:412-413, default false
    static bool UseDefaultUnitImage;
    static bool UseDefaultUnitImage_TechnoAttachment;


    // Loads every field above from FAData.ini [ExtConfigs] through the asset
    // layer.  FA2sp.cpp:368-430 (LoadExtConfigs).  Unknown keys keep the
    // defaults written above, which is what CINI::GetBool/GetInteger do.
    static void Load(const mrender::IniFile& fadata);
};
