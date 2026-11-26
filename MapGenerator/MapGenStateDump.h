#pragma once
// ============================================================================
// MapGenStateDump.h - the ".state" dump the Python renderer reads.
//
// Both front ends write it: MapGeneratorCli.exe (when asked with --state) and
// PreviewHarness.exe (always). One implementation keeps the two byte-identical,
// which matters because Tools/PreviewHarness/preview_render.py parses it.
//
// The dump needs a handful of counters that live in the generator's private
// section. MapGen.h already declares `friend struct TerrainConnectionTool;` for
// the command-line connection checker, so the same adapter is declared here and
// gives the dump - and the report writer - access without touching MapGen.h.
// ============================================================================

#include "MapGen.h"

#include <filesystem>
#include <fstream>

struct TerrainConnectionTool
{
    // One line per cell: x y tile sub level ramp locked mark overlay overlayData.
    // The first line is: map width, map height, base level.
    static bool WriteConnectionState(const RandomMapGenerator& map, const std::filesystem::path& file)
    {
        const auto scene = map.CaptureTerrainConnections();
        std::ofstream out(file);
        if (!out)
            return false;
        out << map.size_.mapWidth << ' ' << map.size_.mapHeight << ' ' << map.baseLevel_ << '\n';
        for (const auto& entry : scene.cells)
        {
            const auto& c = entry.second;
            const auto& xy = entry.first;
            const int mark = xy.first + map.size_.workSide * xy.second;
            out << xy.first << ' ' << xy.second << ' ' << c.tile << ' ' << c.sub << ' '
                << c.level << ' ' << c.ramp << ' ' << c.locked << ' '
                << (map.decorativeTerrain_.empty() ? 0 : int(map.decorativeTerrain_[mark]))
                << ' ' << c.overlay << ' ' << c.overlayData << '\n';
        }
        return static_cast<bool>(out);
    }

    static int PlannedRiverPaths(const RandomMapGenerator& map) { return map.plannedRiverPaths_; }
    static int PlannedLakes(const RandomMapGenerator& map) { return map.plannedLakes_; }
    static int WaterTileIndex(const RandomMapGenerator& map) { return map.waterTileIndex_; }
    static int ShorePieces(const RandomMapGenerator& map) { return map.shorePieces_; }
    static int CliffBase(const RandomMapGenerator& map) { return map.shoreTileIndex_; }
    static int WaterCliffsBase(const RandomMapGenerator& map) { return map.waterCliffsIndex_; }
    static int CliffRampsBase(const RandomMapGenerator& map) { return map.cliffRampsIndex_; }
    static int SlopeSetPiecesBase(const RandomMapGenerator& map) { return map.slopeSetPiecesIndex_; }
    static int RampBase(const RandomMapGenerator& map) { return map.rampBaseIndex_; }
    static int WaterfallBase(const RandomMapGenerator& map, int family) { return map.waterFamily4Base_[family]; }
    static int GreenTile(const RandomMapGenerator& map) { return map.greenTileIndex_; }
    static int ClearToGreenLat(const RandomMapGenerator& map) { return map.clearToGreenLatIndex_; }
    static int ClearToRoughLat(const RandomMapGenerator& map) { return map.clearToRoughLatIndex_; }
    static int ClearToSandLat(const RandomMapGenerator& map) { return map.clearToSandLatIndex_; }
    static int ClearToPaveLat(const RandomMapGenerator& map) { return map.clearToPaveLatIndex_; }
    static int BridgeSet(const RandomMapGenerator& map) { return map.bridgeSetIndex_; }
    static int WoodBridgeSet(const RandomMapGenerator& map) { return map.woodBridgeSetIndex_; }
    static int WaterCaves(const RandomMapGenerator& map) { return map.waterCavesIndex_; }
    static int DestroyableCliffs(const RandomMapGenerator& map) { return map.destroyableCliffsIndex_; }
    static int HeightBase(const RandomMapGenerator& map) { return map.heightBaseIndex_; }
    static int ClearTile(const RandomMapGenerator& map) { return map.clearTileIndex_; }
    static int RoughTile(const RandomMapGenerator& map) { return map.roughTileIndex_; }
    static int SandTile(const RandomMapGenerator& map) { return map.sandTileIndex_; }
    static int SlopeSetPieces2(const RandomMapGenerator& map) { return map.slopeSetPieces2Index_; }
    static int MapWidth(const RandomMapGenerator& map) { return map.size_.mapWidth; }
    static int MapHeight(const RandomMapGenerator& map) { return map.size_.mapHeight; }
    static int VisibleWidth(const RandomMapGenerator& map) { return map.size_.width; }
    static int VisibleHeight(const RandomMapGenerator& map) { return map.size_.height; }
    static int CellCount(const RandomMapGenerator& map) { return map.cellCount_; }
    static int BaseLevel(const RandomMapGenerator& map) { return map.baseLevel_; }
};
