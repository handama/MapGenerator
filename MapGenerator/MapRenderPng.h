#pragma once
// ============================================================================
// MapRenderPng.h - the PNG writer.
//
// FA2sp writes map exports through GDI+ (MapExportFile / "GDI+ in-memory
// bitmap" in CFinalSunDlg::Body.cpp) unless the picture is huge, in which case
// its built-in MapPngEncoder takes over. The project already links gdiplus
// (MapGenRadar.cpp), so this renderer uses the same GDI+ 24bpp save path: it is
// the shortest route to a valid PNG and produces the same bytes GDI+ produced
// for the reference image.
// ============================================================================

#include <cstdint>
#include <string>

namespace mrender
{
// `pixels` is a 32bpp B,G,R,X surface, row-major, pitch = width * 4.
bool WritePng(const std::wstring& path, int width, int height, const uint8_t* pixels, std::string* error);
}   // namespace mrender
