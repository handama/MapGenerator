#pragma once
// ============================================================================
// MapRenderScene.h - the loaded map + its theatre tile table.
//
// MapRenderLoad.* ("data in") produces it; MapRenderDraw.* ("pixels out")
// consumes it.  See MapRenderModel.h for the shared structures.
// ============================================================================

#include "MapRenderAssets.h"
#include "MapRenderModel.h"

namespace mrender
{
struct MapScene
{
    MapModel map;
    TileSetDb tiles;
    ObjectRules rules;

    // rulesmd.ini / artmd.ini text, kept for the object drawing code.
    std::string rulesIni;
    std::string artIni;
};

// Loads <mapPath> and the theatre tile table the map names.  `options.exeDir`
// and `options.gameRoot` configure the asset layer.
bool LoadMapScene(const RenderOptions& options, MapScene& scene, std::string* error);

}   // namespace mrender
