#include "pch.h"
#undef min
#undef max
// ============================================================================
// GDI+ image export with the same JPEG quality as the editor.
//
// The renderer's framebuffer is 32bpp B,G,R,X (see MapRenderBlit.h). GDI+'s
// 24bpp RGB bitmap keeps the same B,G,R byte order in memory, so the only work
// is dropping the X byte into a stride-aligned scanline buffer and letting GDI+
// encode it. The export path FA2sp uses for the reference image is exactly
// "new Bitmap(outputW, outputH, PixelFormat24bppRGB)" + Save(), so this matches
// it byte for byte up to GDI+'s encoder version.
// ============================================================================

#include "MapRenderPng.h"

#include <objidl.h>     // IStream / PROPID must be visible before gdiplus.h
#include <gdiplus.h>
#include <vector>

#pragma comment(lib, "gdiplus.lib")

namespace mrender
{
namespace
{
bool GetEncoderClsid(const wchar_t* mime, CLSID* clsid)
{
    UINT count = 0;
    UINT bytes = 0;
    if (Gdiplus::GetImageEncodersSize(&count, &bytes) != Gdiplus::Ok || bytes == 0)
        return false;

    std::vector<BYTE> buffer(bytes);
    auto* codecs = reinterpret_cast<Gdiplus::ImageCodecInfo*>(buffer.data());
    if (Gdiplus::GetImageEncoders(count, bytes, codecs) != Gdiplus::Ok)
        return false;

    for (UINT i = 0; i < count; ++i)
    {
        if (wcscmp(codecs[i].MimeType, mime) == 0)
        {
            *clsid = codecs[i].Clsid;
            return true;
        }
    }
    return false;
}
}   // namespace

bool WriteRenderImage(const std::wstring& path, int width, int height, const uint8_t* pixels, int pitch,
                      bool lossless, std::string* error)
{
    if (error != nullptr)
        error->clear();
    if (width <= 0 || height <= 0 || pixels == nullptr || pitch / 4 < width)
    {
        if (error != nullptr)
            *error = "invalid image dimensions";
        return false;
    }

    // GDI+ wants 4-byte aligned 24bpp scanlines.
    const int stride = (width * 3 + 3) & ~3;
    std::vector<BYTE> rows(static_cast<size_t>(stride) * static_cast<size_t>(height), 0);
    for (int y = 0; y < height; ++y)
    {
        const uint8_t* src = pixels + static_cast<size_t>(y) * pitch;
        BYTE* dst = rows.data() + static_cast<size_t>(y) * static_cast<size_t>(stride);
        for (int x = 0; x < width; ++x)
        {
            dst[0] = src[0];
            dst[1] = src[1];
            dst[2] = src[2];
            src += 4;
            dst += 3;
        }
    }

    Gdiplus::GdiplusStartupInput input;
    ULONG_PTR token = 0;
    if (Gdiplus::GdiplusStartup(&token, &input, nullptr) != Gdiplus::Ok)
    {
        if (error != nullptr)
            *error = "GdiplusStartup failed";
        return false;
    }

    bool saved = false;
    {
        Gdiplus::Bitmap bitmap(width, height, stride, PixelFormat24bppRGB, rows.data());
        CLSID encoder = {};
        ULONG quality = 80;
        Gdiplus::EncoderParameters parameters{};
        parameters.Count = 1;
        parameters.Parameter[0].Guid = Gdiplus::EncoderQuality;
        parameters.Parameter[0].Type = Gdiplus::EncoderParameterValueTypeLong;
        parameters.Parameter[0].NumberOfValues = 1;
        parameters.Parameter[0].Value = &quality;
        if (bitmap.GetLastStatus() == Gdiplus::Ok && GetEncoderClsid(lossless ? L"image/png" : L"image/jpeg", &encoder))
            saved = bitmap.Save(path.c_str(), &encoder, lossless ? nullptr : &parameters) == Gdiplus::Ok;
        if (!saved && error != nullptr)
            *error = lossless ? "GDI+ PNG save failed" : "GDI+ JPEG save failed";
    }

    Gdiplus::GdiplusShutdown(token);
    return saved;
}

}   // namespace mrender
