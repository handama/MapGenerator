#pragma once
// ============================================================================
// MapRenderScene.h - the loaded map + its theatre tile table.
//
// MapRenderLoad.* ("data in") produces it; MapRenderDraw.* ("pixels out")
// consumes it.  See MapRenderModel.h for the shared structures.
// ============================================================================

#include "MapRenderAssets.h"
#include "MapRenderLighting.h"
#include "MapRenderModel.h"
#include <array>
#include <unordered_map>
#include <unordered_set>

namespace mrender
{
struct FrameworkTile
{
    std::vector<TileBlock> blocks;
    const Palette* palette = nullptr;
};

struct PlayerRegion
{
    int x = -1, y = -1;
    int team = 0;
    std::unordered_set<int> cells;
};

struct BuildingLightingRules
{
    MapLighting::Lamp lamp;
    bool invisibleInGame = false;
};

struct AttachedTileAnimation
{
    std::string name;
    int attachedSubTile = 0;
    int xOffset = 0;
    int yOffset = 0;
    bool waterfall = false;
};

struct MapScene
{
    MapModel map;
    TileSetDb tiles;
    ObjectRules rules;
    std::unordered_map<std::string, BuildingLightingRules> buildingLighting;
    int bridgeSet = -10;
    int woodBridgeSet = -10;
    std::unordered_map<int, AttachedTileAnimation> tileAnimations;
    int heightFrameSet = -1;
    int rampFrameSet = -1;
    const Palette* heightFramePalette = nullptr;
    std::vector<FrameworkTile> frameworkTiles;
    std::array<PlayerRegion, 8> playerRegions;

    // rulesmd.ini / artmd.ini text, kept for the object drawing code.
    std::string rulesIni;
    std::string artIni;
    std::string faDataIni;
    std::vector<std::string> overlayTypes;
};

// Loads the map and tile table from the configured asset layer.
bool LoadMapScene(const RenderOptions& options, MapScene& scene, std::string* error);

}   // namespace mrender
