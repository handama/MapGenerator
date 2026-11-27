#pragma once
// ============================================================================
// MapRenderAssets.h - the game asset stack the renderer reads.
//
// Reproduces FA2sp's file lookup order (CLoadingExt::ReadWholeFile) and its
// mix load order (the 54 archive names in Release/FA2sp.log), so a tile, SHP or
// palette resolves to exactly the bytes the editor would have used.
//
// See docs/ (the renderer design note) and Release/_assetprobe/ for the format
// evidence (MIX header variants + Blowfish key derivation, TMP/SHP layout,
// palette naming).
// ============================================================================

#include "MapRenderModel.h"

#include <cstdint>
#include <string>
#include <vector>

namespace mrender
{
// Westwood CRC name id: crc32 of the uppercased name plus the 4-byte tail patch.
uint32_t MixNameId(std::string_view name);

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
    // `iniDir` / `tileArtDir` are optional first-chance overrides for callers
    // that keep the game data next to the generator instead of in the game
    // install (the generator tree keeps its INIs in MapGenerator\ and
    // its loose TMP art in MapGenerator\ as well): files resolve there before the normal
    // stack and every hit is logged with its source, so a wrong directory is
    // visible in maprender.log.  Both empty => unchanged behaviour.
    bool Configure(const std::wstring& exeDir, const std::wstring& gameRoot, std::string* error,
                   const std::wstring& iniDir = std::wstring(),
                   const std::wstring& tileArtDir = std::wstring());

    // CLoadingExt::ReadWholeFile order:
    //   Resources\HighPriority -> gameRoot loose -> mix stack -> Resources\LowPriority
    bool ReadFile(std::string_view name, std::vector<uint8_t>& out);

    // Same, but returns the text (INI). Applies FA2sp's fa2extra_<name> overlay
    // when that companion exists (Hooks.INI.cpp:753-782).
    bool ReadIni(std::string_view name, std::string& out, bool applyExtra = true);

    // A palette file (768 bytes, 6-bit) expanded with <<2 into a Palette.
    const Palette* LoadPalette(std::string_view name);

    // A theatre tile SHP/TMP decoded into one TileBlock per TMP frame.
    // `hasLetter` builds "{base}{NN}{letter}.{ext}" first, then retries without.
    bool LoadTmp(std::string_view name, std::vector<TileBlock>& outBlocks, std::string* error);
    // Same, and reports the TMP template size in blocks (cblocks_x, cblocks_y).
    bool LoadTmp(std::string_view name, std::vector<TileBlock>& outBlocks, int* blocksX, int* blocksY,
                 std::string* error);

    // A SHP file decoded to ImageDataClassSafe frames (frame-normalised to the
    // SHP canvas). Frames outside [0, FrameCount) yield an empty image.
    std::shared_ptr<IndexedImage> LoadShpFrame(std::string_view name, int frame, const Palette* pal);
    bool HasFile(std::string_view name);

    // Header-only probes (no pixels): the frame count of a SHP, or the
    // block-columns*rows of a TS TMP.  0 when the file is missing or its header
    // is not plausible.  The shadow layer uses frame + ShpFrameCount(name)/2 of
    // the same SHP, exactly like CLoadingExt's SHP shadow pass.
    int ShpFrameCount(std::string_view name);
    int TmpBlockCount(std::string_view name);

    // How many assets the iniDir / tileArtDir overrides resolved, for the log:
    // "iniDir hits 3, tileArt hits 938".  Empty when both overrides are off.
    std::string OverrideSummary() const;

    // Diagnostics.
    const std::string& LastError() const { return lastError_; }
    const std::vector<std::string>& MissingFiles() const { return missing_; }
    const std::wstring& GameRoot() const;
    // The resolved asset root (the folder holding FinalAlert2YR.dat/fa2extra.mix).
    const std::wstring& AssetRoot() const;

    // Where a name would resolve from (loose file or archive) - used by the
    // Python cross-check of the MIX index.
    struct FileInfo
    {
        std::string source;      // "Release/fa2extra.mix", "gameRoot/x.tem", ...
        bool found = false;
        uint64_t offset = 0;
        uint32_t size = 0;
    };
    FileInfo Locate(std::string_view name);

    // Writes the archive stack plus one HIT/MISS line per name to `path`.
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
// CLoadingExt::SetTheaterLetter - the vanilla NewTheater rule.
std::string SetTheaterLetter(const std::string& id, char theaterLetter, bool generic);
// CLoadingExt::GetFileExtension - ".urb" etc.
const char* TheaterFileExtension(char theaterLetter);

}   // namespace mrender
