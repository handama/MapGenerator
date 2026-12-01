// ============================================================================
// MapRenderEntry.cpp - the public entry point the CLI and the GUI call.
// Owned by the integrator; the two halves live in MapRenderLoad.cpp
// ("data in") and MapRenderDraw.cpp ("pixels out").
// ============================================================================

#include "pch.h"

#include "MapRenderDraw.h"
#include "MapRenderScene.h"

namespace mrender
{
bool RenderMap(const RenderOptions& options, std::string* error)
{
    MapScene scene;
    if (!LoadMapScene(options, scene, error))
        return false;
    return DrawScene(scene, options, error);
}

}   // namespace mrender
