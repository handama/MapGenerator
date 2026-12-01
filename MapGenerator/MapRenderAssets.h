#pragma once
// ============================================================================
// MapRenderAssets.h - the game asset stack the renderer reads.
//
// Asset lookup for the standalone DirectDraw renderer.
//
// See docs/ (the renderer design note) and Release/_assetprobe/ for the format
// evidence (MIX header variants + Blowfish key derivation, TMP/SHP layout,
// palette naming).
// ============================================================================

#include "MapRenderModel.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace mrender
{
// Westwood CRC name id: crc32 of the uppercased name plus the 4-byte tail patch.
uint32_t MixNameId(std::string_view name);
std::string PathToUtf8(std::wstring_view path);

enum class AssetSource { Default, Editor };

class AssetLayer
{
public:
    static AssetLayer& Get();

    AssetLayer();
    ~AssetLayer();
    AssetLayer(const AssetLayer&) = delete;
    AssetLayer& operator=(const AssetLayer&) = delete;

    // `exeDir` = the folder holding FinalAlert2YR.dat (mix stack starts here).
    // `gameRoot` empty => read [TS] Exe from <exeDir>\FinalAlert.ini.
    bool Configure(const std::wstring& exeDir, const std::wstring& gameRoot, std::string* error);

    // Editor-only lookup is used for framework art and FA2sp INI overlays.
    bool ReadFile(std::string_view name, std::vector<uint8_t>& out, AssetSource source = AssetSource::Default);

    // Same, but returns the text (INI). Applies FA2sp's fa2extra_<name> overlay
    // when that companion exists (Hooks.INI.cpp:753-782).
    bool ReadIni(std::string_view name, std::string& out, bool applyExtra = true);

    // A palette file (768 bytes, 6-bit) expanded with <<2 into a Palette.
    const Palette* LoadPalette(std::string_view name, AssetSource source = AssetSource::Default);

    // A theatre tile SHP/TMP decoded into one TileBlock per TMP frame.
    // `hasLetter` builds "{base}{NN}{letter}.{ext}" first, then retries without.
    bool LoadTmp(std::string_view name, std::vector<TileBlock>& outBlocks, std::string* error);
    // Same, and reports the TMP template size in blocks (cblocks_x, cblocks_y).
    bool LoadTmp(std::string_view name, std::vector<TileBlock>& outBlocks, int* blocksX, int* blocksY,
                 std::string* error, AssetSource source = AssetSource::Default);

    // A SHP file decoded to ImageDataClassSafe frames (frame-normalised to the
    // SHP canvas). Frames outside [0, FrameCount) yield an empty image.
    std::shared_ptr<IndexedImage> LoadShpFrame(std::string_view name, int frame, const Palette* pal);
    bool HasFile(std::string_view name);

    // Header-only probes (no pixels): the frame count of a SHP, or the
    // block-columns*rows of a TS TMP.  0 when the file is missing or its header
    // is not plausible.  The shadow layer uses frame + ShpFrameCount(name)/2 of
    // the same SHP, exactly like CLoadingExt's SHP shadow pass.
    int ShpFrameCount(std::string_view name);
    bool IsShpFrameMarked(std::string_view name, int frame);
    int TmpBlockCount(std::string_view name);

    // Diagnostics.
    const std::string& LastError() const { return lastError_; }
    const std::vector<std::string>& MissingFiles() const { return missing_; }
    const std::wstring& GameRoot() const;
    // The resolved asset root (the folder holding FinalAlert2YR.dat/fa2extra.mix).
    const std::wstring& AssetRoot() const;
    const std::string& EditorIni() const;

    // Where a name would resolve from (loose file or archive).
    struct FileInfo
    {
        std::string source;      // "Release/fa2extra.mix", "gameRoot/x.tem", ...
        bool found = false;
    };
    FileInfo Locate(std::string_view name);

    // Writes UTF-8 archive order and one HIT/MISS line per name, with source labels only.
    void DumpDiagnostics(const std::wstring& path, const std::vector<std::string>& names);

private:
    std::string lastError_;
    std::vector<std::string> missing_;
    // Opaque implementation state (mix index, file handles, caches).
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

// ---------------------------------------------------------------------------
// File naming helpers (CLoadingExt)
// ---------------------------------------------------------------------------
// ".tem" / ".sno" / ".urb" / ".ubn" / ".des" / ".lun" for a theatre letter.
const char* TheaterTileExtension(char theaterLetter);
// FAData [TheaterSuffixes] default: TEMPERATE=TEM, SNOW=SNO, URBAN=URB, ...
char TheaterSuffixLetter(const std::string& theaterName);
// CLoadingExt::GetFullPaletteName - replaces "~~~" and appends ".pal".
std::string FullPaletteName(std::string name, char theaterLetter);
// CLoadingExt::SetTheaterLetter and SetGenericTheaterLetter.
std::string SetTheaterLetter(const std::string& id, char theaterLetter, bool generic, bool ares = false);
// CLoadingExt::GetFileExtension - ".urb" etc.
const char* TheaterFileExtension(char theaterLetter);
std::string MergeRenderIni(std::string_view base, std::string_view overrides);

}   // namespace mrender
