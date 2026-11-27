// ============================================================================
// MapRenderEntry.cpp - the public entry point the CLI and the GUI call.
// Owned by the integrator; the two halves live in MapRenderLoad.cpp
// ("data in") and MapRenderDraw.cpp ("pixels out").
// ============================================================================

#include "pch.h"

#include "MapRenderDraw.h"
#include "MapRenderScene.h"

namespace
{
void Trace(const char* text)
{
    char path[MAX_PATH] = "";
    if (GetModuleFileNameA(nullptr, path, MAX_PATH) == 0)
        return;
    if (char* slash = strrchr(path, '\\'))
        slash[1] = '\0';
    strcat_s(path, "maprender.log");
    FILE* file = nullptr;
    if (fopen_s(&file, path, "a") != 0 || file == nullptr)
        return;
    fprintf(file, "%s\n", text);
    fclose(file);
}
}   // namespace

namespace mrender
{
bool RenderMapToPng(const RenderOptions& options, std::string* error)
{
    MapScene scene;
    if (!LoadMapScene(options, scene, error))
        return false;
    return DrawSceneToPng(scene, options, error);
}

}   // namespace mrender
