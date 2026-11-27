#pragma once
// ============================================================================
// MapRenderDraw.h - the FA2sp draw pipeline, software (ddraw) path.
//
// Port of:
//   FA2sp\Ext\CIsoView\Body.Blit.cpp        the blitters
//   FA2sp\Ext\CIsoView\Body.DrawObjects.cpp DrawMap (layers, objects)
//   FA2sp\Miscs\Palettes.cpp                lighting + palette remap
//   FA2sp\Ext\CFinalSunDlg\Body.cpp         the crop / tile-scan export loop
// ============================================================================

#include "MapRenderModel.h"
#include "MapRenderScene.h"

namespace mrender
{
// Renders `scene` per `options` and writes `options.outputPng`.
// The image is `width*2`-free: the size comes from the LocalSize / full-map
// crop maths, i.e. exactly what CFinalSunDlg::renderMap computes.
bool DrawSceneToPng(const MapScene& scene, const RenderOptions& options, std::string* error);

// Convenience: load + draw.  Implemented in the loader/draw pair.
bool RenderMapToPng(const RenderOptions& options, std::string* error);

}   // namespace mrender
