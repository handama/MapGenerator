#include "ExtConfigs.h"

// ---------------------------------------------------------------------------
// FA2sp.cpp:368-430 - LoadExtConfigs.  Every value below comes from
// FAData.ini [ExtConfigs] with exactly the key name and default FA2sp uses;
// a missing key therefore yields the FA2sp default, and `DirectXRendering` is
// the only field pinned to false (see ExtConfigs.h).
// ---------------------------------------------------------------------------

bool ExtConfigs::ExtFacings = false;                    // FA2sp.cpp:374
bool ExtConfigs::ExtTilts = false;                      // FA2sp.cpp:375
bool ExtConfigs::ExtWaypoints = false;                  // FA2sp.cpp:373
bool ExtConfigs::UseStrictNewTheater = false;           // FA2sp.cpp:421
bool ExtConfigs::NewTheaterType = false;                // Hooks.INI.cpp (Ares table)
bool ExtConfigs::ArtImageSwap = false;                  // FA2sp.cpp:415
bool ExtConfigs::InGameDisplay_Shadow = true;           // FA2sp.cpp:408, default true
bool ExtConfigs::InGameDisplay_AlphaImage = true;       // InGameDisplay.AlphaImage, default true
bool ExtConfigs::InGameDisplay_Deploy = true;           // FA2sp.cpp:410, default true
bool ExtConfigs::InGameDisplay_Water = true;            // FA2sp.cpp:411, default true
bool ExtConfigs::InGameDisplay_Damage = true;           // FA2sp.cpp:412, default true
bool ExtConfigs::InGameDisplay_Hover = true;            // FA2sp.cpp:413, default true
bool ExtConfigs::HideNoRubbleBuilding = false;          // FA2sp.cpp:506
bool ExtConfigs::InGameDisplay_RemapableOverlay = true; // default true
int ExtConfigs::OverlayDataLimit = 60;                  // FA2sp.cpp:384-385
bool ExtConfigs::UseDefaultUnitImage = false;           // FA2sp.cpp:426
bool ExtConfigs::UseDefaultUnitImage_TechnoAttachment = false;  // FA2sp.cpp:427

void ExtConfigs::Load(const mrender::IniFile& fadata)
{
    const char* section = "ExtConfigs";

    ExtConfigs::ExtFacings = fadata.Bool(section, "ExtFacings", ExtConfigs::ExtFacings);
    ExtConfigs::ExtTilts = fadata.Bool(section, "ExtTilts", ExtConfigs::ExtTilts);
    ExtConfigs::ExtWaypoints = fadata.Bool(section, "ExtWaypoints", ExtConfigs::ExtWaypoints);
    ExtConfigs::UseStrictNewTheater =
        fadata.Bool(section, "UseStrictNewTheater", ExtConfigs::UseStrictNewTheater);
    ExtConfigs::NewTheaterType = fadata.Bool(section, "NewTheaterType", ExtConfigs::NewTheaterType);
    ExtConfigs::ArtImageSwap = fadata.Bool(section, "ArtImageSwap", ExtConfigs::ArtImageSwap);

    ExtConfigs::InGameDisplay_Shadow =
        fadata.Bool(section, "InGameDisplay.Shadow", ExtConfigs::InGameDisplay_Shadow);
    ExtConfigs::InGameDisplay_AlphaImage =
        fadata.Bool(section, "InGameDisplay.AlphaImage", ExtConfigs::InGameDisplay_AlphaImage);
    ExtConfigs::InGameDisplay_Deploy =
        fadata.Bool(section, "InGameDisplay.Deploy", ExtConfigs::InGameDisplay_Deploy);
    ExtConfigs::InGameDisplay_Water =
        fadata.Bool(section, "InGameDisplay.Water", ExtConfigs::InGameDisplay_Water);
    ExtConfigs::InGameDisplay_Damage =
        fadata.Bool(section, "InGameDisplay.Damage", ExtConfigs::InGameDisplay_Damage);
    ExtConfigs::InGameDisplay_Hover =
        fadata.Bool(section, "InGameDisplay.Hover", ExtConfigs::InGameDisplay_Hover);
    ExtConfigs::HideNoRubbleBuilding =
        fadata.Bool(section, "HideNoRubbleBuilding", ExtConfigs::HideNoRubbleBuilding);
    ExtConfigs::InGameDisplay_RemapableOverlay =
        fadata.Bool(section, "InGameDisplay.RemapableOverlay", ExtConfigs::InGameDisplay_RemapableOverlay);

    ExtConfigs::OverlayDataLimit =
        fadata.Int(section, "OverlayDataLimit", ExtConfigs::OverlayDataLimit);
    // FA2sp.cpp:385 clamps to [1,256].
    if (ExtConfigs::OverlayDataLimit < 1)
        ExtConfigs::OverlayDataLimit = 1;
    if (ExtConfigs::OverlayDataLimit > 256)
        ExtConfigs::OverlayDataLimit = 256;

    ExtConfigs::UseDefaultUnitImage =
        fadata.Bool(section, "UseDefaultUnitImage", ExtConfigs::UseDefaultUnitImage);
    ExtConfigs::UseDefaultUnitImage_TechnoAttachment = fadata.Bool(
        section, "UseDefaultUnitImage.TechnoAttachment", ExtConfigs::UseDefaultUnitImage_TechnoAttachment);
}
