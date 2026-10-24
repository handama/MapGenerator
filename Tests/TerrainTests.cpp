#include <windows.h>
#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <set>
#include <filesystem>
#include <fstream>
#include <iterator>
#include "MapGen.h"

struct TerrainTests
{
    inline static int failures = 0;
    inline static std::filesystem::path rampDir;

    void LoadRampAttrs(RandomMapGenerator& map)
    {
        if (map.tileCellAttrs_.size() < static_cast<size_t>(map.slopeSetPiecesIndex_ + 10))
            map.tileCellAttrs_.resize(static_cast<size_t>(map.slopeSetPiecesIndex_ + 10));
        for (int i = 0; i < 10; ++i)
        {
            wchar_t name[32] = {};
            swprintf_s(name, L"ramp%02d.tem", i + 1);
            std::ifstream file(rampDir / name, std::ios::binary);
            std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)), {});
            Check(!bytes.empty(), "actual ramp TMP available");
            RandomMapGenerator::ParseTmpBuffer(map.tileCellAttrs_[map.slopeSetPiecesIndex_ + i],
                bytes.data(), static_cast<int>(bytes.size()));
        }
    }
    void LoadTheaterFixture(RandomMapGenerator& map, int theater)
    {
        const auto root = rampDir.parent_path().parent_path()
            / L"MapGenerator-master" / L"Tile\u8d44\u6e90"
            / (theater ? L"\u96ea\u5730" : L"\u6e29\u548c");
        const auto ini = std::filesystem::path(RandomMapGenerator::s_gameIniDir)
            / (theater ? L"snowmd.ini" : L"temperatmd.ini");
        int running = 0, loaded = 0;
        for (int set = 0; set < 1000; ++set)
        {
            wchar_t section[32] = {}, base[128] = {};
            swprintf_s(section, L"TileSet%04d", set);
            const int count = GetPrivateProfileIntW(section, L"TilesInSet", 0, ini.c_str());
            if (count <= 0) continue;
            GetPrivateProfileStringW(section, L"FileName", L"", base, 128, ini.c_str());
            map.tileCellAttrs_.resize(static_cast<size_t>(running + count));
            for (int k = 0; k < count; ++k)
            {
                wchar_t name[160] = {};
                swprintf_s(name, L"%s%02d.%s", base, k + 1, theater ? L"sno" : L"tem");
                std::ifstream file(root / name, std::ios::binary);
                std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(file)), {});
                if (bytes.empty()) continue;
                RandomMapGenerator::ParseTmpBuffer(map.tileCellAttrs_[running + k],
                    bytes.data(), static_cast<int>(bytes.size()));
                ++loaded;
            }
            running += count;
        }
        std::printf("theater fixture loaded=%d tiles=%d\n", loaded, running);
        Check(loaded >= 250, "real theater TMP fixture is available");
    }

    void Check(bool condition, const char* message)
    {
        if (!condition)
        {
            std::printf("FAIL: %s\n", message);
            ++failures;
        }
    }

    MapGenConfig Config(uint32_t seed, int theater = 0, int cliffDensity = 50,
                        int waterAmount = 0)
    {
        RandomMapGenerator options;
        MapGenConfig cfg{};
        cfg.landType = RmLandType::Mountainous;
        cfg.theater = theater;
        cfg.playerCount = 4;
        cfg.sizeSlider = 1;
        cfg.mapRngSeed = seed;
        cfg.global = options.RollGlobalOptions(seed);
        cfg.global.cliffMassifs = 5;
        cfg.global.cliffTerraces = 3;
        cfg.global.ruggedness = 60;
        cfg.global.cliffDensity = cliffDensity;
        cfg.global.waterAmount = waterAmount;
        cfg.waterAmount = waterAmount;
        return cfg;
    }

    void Prepare(RandomMapGenerator& map, uint32_t seed = 123, int theater = 0)
    {
        Check(map.GenerateMapBody(Config(seed, theater)), "map initialization");
        Check(map.shoreTileIndex_ >= 0 && map.slopeSetPiecesIndex_ >= 0,
              "theater INI and tile families available");
        LoadRampAttrs(map);
    }

    template<class F> void ForCells(RandomMapGenerator& map, F fn)
    {
        CellIterator it;
        it.Reset(map.cellSlots_, map.size_.mapWidth, map.slotStride_);
        while (MapCell* c = it.Next())
            fn(c, static_cast<int16_t>(c->MapCoords & 0xffff),
               static_cast<int>(static_cast<uint32_t>(c->MapCoords) >> 16));
    }

    void CheckHeightRange(RandomMapGenerator& map)
    {
        int lowest = 1000, highest = -1;
        ForCells(map, [&](MapCell* c, int, int) {
            lowest = (std::min)(lowest, c->Level);
            highest = (std::max)(highest, c->Level);
            if (c->SlopeIndex != 0)
                Check(c->Level + (c->SlopeIndex >= 13 && c->SlopeIndex <= 16 ? 2 : 1)
                      <= RandomMapGenerator::kMaxTerrainLevel, "highest slope corner remains at most twelve");
        });
        Check(lowest >= 0 && highest <= RandomMapGenerator::kMaxTerrainLevel,
              "all terrain levels lie in zero through twelve");
    }

    uint64_t Fingerprint(RandomMapGenerator& map)
    {
        uint64_t hash = 14695981039346656037ULL;
        ForCells(map, [&](MapCell* c, int x, int y) {
            const int values[] = { x, y, c->IsoTileTypeIndex, c->Height,
                                   c->Level, c->SlopeIndex };
            for (int v : values)
            {
                hash ^= static_cast<uint32_t>(v);
                hash *= 1099511628211ULL;
            }
        });
        return hash;
    }

    int UnreachablePlateauCells(RandomMapGenerator& map)
    {
        static const int offsets[5][4] = {
            { 0, 0, 0, 0 }, { 0, 1, 1, 0 }, { 0, 0, 1, 1 },
            { 1, 0, 0, 1 }, { 1, 1, 0, 0 }
        };
        const int dx[4] = { 1, 0, -1, 0 }, dy[4] = { 0, 1, 0, -1 };
        const int edgeA[4][2] = { {1,2}, {3,2}, {0,3}, {0,1} };
        const int edgeB[4][2] = { {0,3}, {0,1}, {1,2}, {3,2} };
        std::vector<uint8_t> seen(static_cast<size_t>(map.slotRows_) * map.slotStride_);
        std::vector<MapCell*> pending;
        auto traversable = [&](const MapCell* c) {
            return c && !map.IsWaterTile(c) && !map.IsShoreTile(c)
                && c->SlopeIndex <= 4
                && !(c->IsoTileTypeIndex >= map.shoreTileIndex_
                     && c->IsoTileTypeIndex < map.shoreTileIndex_ + 40);
        };
        ForCells(map, [&](MapCell* c, int x, int y) {
            if (traversable(c) && c->Level == map.baseLevel_ && c->SlopeIndex == 0)
            {
                seen[x + y * map.slotStride_] = 1;
                pending.push_back(c);
            }
        });
        while (!pending.empty())
        {
            MapCell* c = pending.back(); pending.pop_back();
            const int x = static_cast<int16_t>(c->MapCoords & 0xffff);
            const int y = static_cast<int>(static_cast<uint32_t>(c->MapCoords) >> 16);
            for (int d = 0; d < 4; ++d)
            {
                MapCell* n = map.GetCellAt(x + dx[d], y + dy[d]);
                if (!traversable(n)) continue;
                const size_t idx = static_cast<size_t>(y + dy[d]) * map.slotStride_ + x + dx[d];
                if (seen[idx]) continue;
                bool linked = true;
                for (int k = 0; k < 2; ++k)
                    if (c->Level + offsets[c->SlopeIndex][edgeA[d][k]]
                        != n->Level + offsets[n->SlopeIndex][edgeB[d][k]]) linked = false;
                if (!linked) continue;
                seen[idx] = 1; pending.push_back(n);
            }
        }
        int unreachable = 0;
        int endPieces = 0;
        ForCells(map, [&](MapCell* c, int x, int y) {
            if (traversable(c) && c->Level > map.baseLevel_ && c->SlopeIndex == 0
                && map.IsWithinUsableArea(CellStruct{static_cast<int16_t>(x), static_cast<int16_t>(y)}, true)
                && !seen[x + y * map.slotStride_])
            {
                if (c->IsoTileTypeIndex >= map.slopeSetPiecesIndex_
                    && c->IsoTileTypeIndex < map.slopeSetPiecesIndex_ + 10)
                    ++endPieces;
                else
                {
                    if (unreachable < 3)
                    {
                        std::printf("unreachable (%d,%d) level=%d tile=%d\n", x, y, c->Level, c->IsoTileTypeIndex);
                        for (int d = 0; d < 4; ++d)
                        {
                            const MapCell* n = map.GetCellAt(x + dx[d], y + dy[d]);
                            if (n) std::printf("  neighbor tile=%d level=%d slope=%d\n", n->IsoTileTypeIndex, n->Level, n->SlopeIndex);
                        }
                    }
                    ++unreachable;
                }
            }
        });
        std::printf("connectivity: unresolved-ramp-end-art=%d unreachable-flat=%d\n", endPieces, unreachable);
        return unreachable;
    }

    int CornerHeight(const MapCell* c, int corner)
    {
        static const int offsets[19][4] = {
            {0,0,0,0}, {0,1,1,0}, {0,0,1,1}, {1,0,0,1}, {1,1,0,0},
            {0,0,1,0}, {0,0,0,1}, {1,0,0,0}, {0,1,0,0},
            {0,1,1,1}, {1,0,1,1}, {1,1,0,1}, {1,1,1,0},
            {0,1,2,1}, {1,0,1,2}, {2,1,0,1}, {1,2,1,0}, {0,1,0,1}, {1,0,1,0}
        };
        return c->Level + (c->SlopeIndex < 19 ? offsets[c->SlopeIndex][corner] : 0);
    }

    void ActualRampJoins()
    {
        static const int corners[19][4] = {
            {0,0,0,0}, {0,1,1,0}, {0,0,1,1}, {1,0,0,1}, {1,1,0,0},
            {0,0,1,0}, {0,0,0,1}, {1,0,0,0}, {0,1,0,0},
            {0,1,1,1}, {1,0,1,1}, {1,1,0,1}, {1,1,1,0},
            {0,1,2,1}, {1,0,1,2}, {2,1,0,1}, {1,2,1,0}, {0,1,0,1}, {1,0,1,0}
        };
        const int dx[4] = {1,0,-1,0}, dy[4] = {0,1,0,-1};
        const int edgeA[4][2] = {{1,2},{3,2},{0,3},{0,1}};
        const int edgeB[4][2] = {{0,3},{0,1},{1,2},{3,2}};
        const int gx[4] = {0,1,1,0}, gy[4] = {0,0,1,1};
        for (int piece = 0; piece < 10; ++piece)
        {
            int joined = 0;
            auto source = std::make_unique<RandomMapGenerator>();
            Prepare(*source);
            const auto attrs = source->tileCellAttrs_[source->slopeSetPiecesIndex_ + piece];
            const int width = attrs[0].cellsInX, rows = attrs[0].cellsInY;
            const int ax = source->size_.mapWidth, ay = source->size_.mapHeight;
            source->PlaceWaterDetailTile(source->slopeSetPiecesIndex_ + piece, ax | (ay << 16), 0, 8);
            for (int k = 0; k < width * rows; ++k)
            {
                const MapCell* placed = source->GetCellAt(ax + k % width, ay + k / width);
                Check(attrs[k].hasFrame ? placed->IsoTileTypeIndex == source->slopeSetPiecesIndex_ + piece
                    && placed->Height == k : placed->IsoTileTypeIndex == 0 && placed->Height == 0 && placed->Level == 4,
                    "TMP offset-zero subtiles are never stamped, valid subtiles retain exact anchor and index");
            }
            Check(piece != 0 || (!attrs[0].hasFrame && !attrs[9].hasFrame), "ramp01 excludes subtiles zero and nine");
            for (int k = 0; k < width * rows; ++k)
            {
                const TileCellAttr& a = attrs[k];
                if (!a.hasFrame || a.terrainType != 13 || a.rampType >= 19) continue;
                for (int d = 0; d < 4; ++d)
                {
                    const int col = k % width, row = k / width;
                    const int nc = col + dx[d], nr = row + dy[d];
                    if (nc >= 0 && nc < width && nr >= 0 && nr < rows && attrs[nc + nr * width].hasFrame) continue;
                    const int h0 = 4 + a.heightOffset + corners[a.rampType][edgeA[d][0]];
                    const int h1 = 4 + a.heightOffset + corners[a.rampType][edgeA[d][1]];
                    if ((std::max)(h0, h1) > 10) continue;
                    auto map = std::make_unique<RandomMapGenerator>();
                    Prepare(*map);
                    ForCells(*map, [&](MapCell* c, int, int) { c->Level = h0; });
                    const int x = map->size_.mapWidth, y = map->size_.mapHeight;
                    map->PlaceWaterDetailTile(map->slopeSetPiecesIndex_ + piece, x | (y << 16), 0, 8);
                    MapCell* fixed = map->GetCellAt(x + col, y + row);
                    MapCell* neighbor = map->GetCellAt(x + nc, y + nr);
                    Check(fixed->Level == 4 + a.heightOffset && fixed->SlopeIndex == a.rampType,
                          "placed end piece uses actual TMP Z and ramp type");
                    const int tile = fixed->IsoTileTypeIndex, sub = fixed->Height;
                    map->RecalcAttributes(fixed, -1);
                    Check(fixed->IsoTileTypeIndex == tile && fixed->Height == sub && fixed->SlopeIndex == a.rampType,
                          "end piece survives real attribute recalculation");
                    map->MarkHillProtection();
                    Check(map->WorkAt(x + nc, y + nr).Byte(69) == 0 && map->CanHostSlope(static_cast<int16_t>(x + nc), static_cast<int16_t>(y + nr)),
                          "ordinary slope can touch end piece without flat apron");
                    map->BuildElevationGrid();
                    const int base = x + nc + (y + nr) * map->elevStride_;
                    for (int i = 0; i < 2; ++i)
                    {
                        const int kCorner = edgeB[d][i];
                        Check(map->elevGrid_[base + gx[kCorner] + gy[kCorner] * map->elevStride_].corner
                              == 15 * (i == 0 ? h0 : h1),
                              "shared endpoint is seeded from actual end-piece corner");
                    }
                    for (int i = 0; i < 4; ++i)
                    {
                        auto& point = map->elevGrid_[base + gx[i] + gy[i] * map->elevStride_];
                        if (i != edgeB[d][0] && i != edgeB[d][1] && !point.blocked)
                            point.corner = 15 * ((std::max)(h0, h1) + (h0 == h1 ? 1 : 0));
                        point.touched = 1;
                    }
                    neighbor->Height = 7;
                    map->FinalizeElevationSlopes();
                    Check(neighbor->SlopeIndex != 0 && neighbor->Height == 0,
                          "ordinary slope generated directly beside fixed end piece with valid sub-index");
                    for (int i = 0; i < 2; ++i)
                        Check(fixed->Level + corners[fixed->SlopeIndex][edgeA[d][i]]
                            == neighbor->Level + corners[neighbor->SlopeIndex][edgeB[d][i]],
                            "ordinary slope and actual end piece share both edge heights");
                    ++joined;
                }
            }
            Check(joined > 0, "every actual ramp end supports a direct ordinary slope join");
            std::printf("actual ramp%02d direct joins=%d\n", piece + 1, joined);
        }
    }

    void RampWriteBounds()
    {
        for (int builder : {5, 7})
        for (int fringe = 0; fringe < (builder == 7 ? 3 : 1); ++fringe)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                const bool high = builder == 7 ? cy <= y : cy >= y;
                c->Level = high ? 8 : 4;
                map->WorkAt(cx, cy).data[14] = high ? 1 : 0;
            });
            MapRegion* low = map->CreateRegionRecord(map->GetCellAt(x, y + (builder == 7 ? 1 : -1))->MapCoords);
            MapRegion* high = map->CreateRegionRecord(map->GetCellAt(x, y)->MapCoords);
            const int bx = fringe == 0 ? x + 8 : x;
            const int by = builder == 7 ? (fringe == 0 ? y + 2 : y + 8 + fringe) : y - 2;
            MapCell* platform = map->GetCellAt(bx, by);
            platform->IsoTileTypeIndex = map->slopeSetPiecesIndex_;
            platform->Height = 3;
            platform->Level = 8;
            platform->SlopeIndex = 0;
            const uint64_t before = Fingerprint(*map);
            Check(!map->StraightRampAt(high, map->GetCellAt(x,y), low->id, true), "preview rejects old ramp in previously unchecked fringe");
            const CellStruct from{static_cast<int16_t>(builder == 7 ? x-4 : x+4), static_cast<int16_t>(builder == 7 ? y+1 : y-1)};
            const CellStruct to{static_cast<int16_t>(builder == 7 ? x+4 : x-4), from.Y};
            const int made = builder == 7 ? map->RampBuilder7(high,from,to,low->id) : map->RampBuilder5(high,from,to,low->id);
            Check(made == 0 && before == Fingerprint(*map), "builder rejects entire write footprint atomically");
            Check(platform->Level == 8 && platform->Height == 3, "ramp01 subtile three is not lowered by another ramp");
        }
    }

    void RampCornerMask()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        ForCells(*map, [](MapCell* c, int, int) { c->Level = 4; });
        const int x = map->size_.mapWidth, y = map->size_.mapHeight;
        map->PlaceWaterDetailTile(map->slopeSetPiecesIndex_, x | (y<<16), 0, 8);
        MapCell* platform = map->GetCellAt(x,y+1);
        Check(platform->Height == 3 && platform->Level == 8, "actual ramp01 platform starts at top level");
        MapCell* corner = map->GetCellAt(x-1,y+1);
        map->GetCellAt(x-1,y)->Level = 8;
        Check((map->CliffMask(corner) & 0x02) == 0,
              "ramp top does not create a new cliff edge inside the opening");
        map->PlaceCliffPiece(corner,-1);
        Check(platform->Level == 8, "corner placement preserves ramp01 platform");
    }

    void FailedRampLeavesCliffs()
    {
        const int dx[4]={0,1,0,-1}, dy[4]={-1,0,1,0};
        for (int d=0; d<4; ++d)
        {
            auto map=std::make_unique<RandomMapGenerator>();
            Prepare(*map);
            const int x=map->size_.mapWidth, y=map->size_.mapHeight;
            ForCells(*map,[&](MapCell* c,int cx,int cy) {
                const bool high=(cx-x)*dx[d]+(cy-y)*dy[d]<=0;
                c->Level=high ? 8 : 4;
                map->WorkAt(cx,cy).data[14]=high ? 1 : 0;
            });
            map->CreateRegionRecord(map->GetCellAt(x+dx[d],y+dy[d])->MapCoords);
            MapRegion* high=map->CreateRegionRecord(map->GetCellAt(x,y)->MapCoords);
            MapCell* obstruction=map->GetCellAt(x+5*dx[d],y+5*dy[d]);
            obstruction->IsoTileTypeIndex=map->greenTileIndex_;
            const uint64_t before=Fingerprint(*map);
            Check(!map->StraightRampAt(high,map->GetCellAt(x,y),0), "blocked ramp is rejected before any writes");
            Check(before==Fingerprint(*map), "failed ramp leaves original cliff height field intact");
            map->FixCliffLevels();
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            int walls=0;
            for (int t=-2;t<=2;++t)
            for (int n=0;n<=2;++n)
            {
                const MapCell* c=map->GetCellAt(x+dx[d]*n-dy[d]*t,y+dy[d]*n+dx[d]*t);
                if (c && c->IsoTileTypeIndex>=map->shoreTileIndex_ && c->IsoTileTypeIndex<map->shoreTileIndex_+40) ++walls;
            }
            Check(walls>0, "rejected ramp site is covered by normal cliff art");
            CheckHeightRange(*map);
        }
    }

    void LongCliffCoverage()
    {
        for (int direction = 0; direction < 4; ++direction)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 2026);
            const int nx[4] = {0,1,0,-1}, ny[4] = {-1,0,1,0};
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                const bool high = (cx-x)*nx[direction]+(cy-y)*ny[direction] <= 0;
                c->Level = high ? 8 : 4;
                map->WorkAt(cx,cy).data[14] = high ? 1 : 0;
            });
            map->CreateRegionRecord(map->GetCellAt(x+nx[direction],y+ny[direction])->MapCoords);
            map->CreateRegionRecord(map->GetCellAt(x,y)->MapCoords);
            std::vector<int> eligible;
            for (int t = -map->size_.mapWidth; t <= map->size_.mapWidth; ++t)
            {
                const int cx=x-ny[direction]*t, cy=y+nx[direction]*t;
                MapCell* c=map->GetCellAt(cx,cy);
                if (c && map->StraightRampAt(map->FindRegionById(1),c,0,true)) eligible.push_back(t);
            }
            Check(eligible.size() > 50, "long cliff fixture spans more than fifty legal anchor cells");
            map->PlaceStraightRamps();
            std::vector<int> openings;
            for (int t : eligible)
            {
                const MapCell* c=map->GetCellAt(x+nx[direction]-ny[direction]*t,y+ny[direction]+nx[direction]*t);
                if (c && c->IsoTileTypeIndex >= map->rampBaseIndex_ && c->IsoTileTypeIndex < map->rampBaseIndex_+4)
                    openings.push_back(t);
            }
            Check(!openings.empty(), "long cliff receives ramps");
            for (int t : eligible)
            {
                int nearest=10000;
                for (int o : openings) nearest=(std::min)(nearest,std::abs(o-t));
                Check(nearest <= 25, "long cliff legal anchor is within twenty-five cells of an opening");
            }
        }
    }

    void StraightRamps()
    {
        const int dx[] = { 0, 1, 0, -1 };
        const int dy[] = { -1, 0, 1, 0 };
        for (int theater = 0; theater < 2; ++theater)
        for (int direction = 0; direction < 4; ++direction)
        for (int automatic = 0; automatic < 2; ++automatic)
        for (int topLevel : { 4, 8, 12 })
        for (int span : { 8, 10, 12 })
        {
            if (!automatic && span != 8) continue;
            const int halfWidth = (span - 6) / 2;
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 123, theater);
            const int x = map->size_.mapWidth;
            const int y = map->size_.mapHeight;
            const int nx = dx[direction], ny = dy[direction];
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                const bool high = (cx - x) * nx + (cy - y) * ny <= 0;
                c->Level = high ? topLevel : topLevel - 4;
                c->IsoTileTypeIndex = 0;
                c->SlopeIndex = 0;
                map->workCells_[cx + map->size_.workSide * cy].data[14] = high ? 1 : 0;
            });
            MapRegion* low = map->CreateRegionRecord(map->GetCellAt(x + nx, y + ny)->MapCoords);
            MapRegion* high = map->CreateRegionRecord(map->GetCellAt(x, y)->MapCoords);
            Check(low->id == 0 && high->id == 1, "region zero is valid");
            MapCell* footObstacle = map->GetCellAt(x + nx * 5, y + ny * 5);
            footObstacle->IsoTileTypeIndex = map->waterTileIndex_;
            const uint64_t blockedHash = Fingerprint(*map);
            Check(!map->StraightRampAt(high, map->GetCellAt(x, y), -1),
                  "ramp cannot terminate in water");
            Check(Fingerprint(*map) == blockedHash, "blocked ramp leaves terrain unchanged");
            footObstacle->IsoTileTypeIndex = 0;
            const uint64_t interiorHash = Fingerprint(*map);
            Check(!map->StraightRampAt(high, map->GetCellAt(x - nx * 6, y - ny * 6), -1),
                  "no ramp pit carved inside plateau");
            Check(Fingerprint(*map) == interiorHash, "interior rejection leaves terrain unchanged");
            const R250Random rngBefore = map->RNG();
            Check(map->StraightRampAt(high, map->GetCellAt(x, y), -1, true, span), "legal ramp preview succeeds");
            Check(Fingerprint(*map) == interiorHash, "ramp preview is read only");
            R250Random rngExpected = rngBefore, rngActual = map->RNG();
            Check(rngExpected.Next() == rngActual.Next(), "ramp preview consumes no RNG");
            const bool made = automatic
                ? map->StraightRampAt(high, map->GetCellAt(x, y), -1, false, span)
                : map->CarveRampAt(high, CellStruct{ static_cast<int16_t>(x), static_cast<int16_t>(y) }, 0, 0.0f) != 0;
            Check(made, "straight ramp on flat cliff in each direction");
            if (!made)
                continue;
            for (int t = -halfWidth; t <= halfWidth; ++t)
            for (int n = 1; n <= 4; ++n)
            {
                MapCell* c = map->GetCellAt(x + nx * n - ny * t, y + ny * n + nx * t);
                Check(c && c->Level == topLevel - n && c->SlopeIndex != 0,
                      "three-wide monotone slope descends outward");
            }
            for (int t = -halfWidth; t <= halfWidth; ++t)
            {
                const MapCell* top = map->GetCellAt(x - ny * t, y + nx * t);
                const MapCell* foot = map->GetCellAt(x + nx * 5 - ny * t, y + ny * 5 + nx * t);
                Check(top && top->Level == topLevel, "top joins original plateau directly");
                Check(foot && foot->Level == topLevel - 4 && foot->SlopeIndex == 0,
                      "foot joins original external flat apron");
            }
            int endPieces = 0;
            ForCells(*map, [&](MapCell* c, int, int) {
                if (c->IsoTileTypeIndex >= map->slopeSetPiecesIndex_
                    && c->IsoTileTypeIndex < map->slopeSetPiecesIndex_ + 10)
                {
                    ++endPieces;
                    Check(map->TileCellHasFrame(c->IsoTileTypeIndex, c->Height), "no invalid ramp subtile placed by builder");
                }
                Check(c->Level >= topLevel - 4 && c->Level <= topLevel,
                      "ramp stays inside the selected four-level elevation interval");
            });
            Check(endPieces >= 14, "original multi-cell ramp end pieces retained");
            map->FixCliffLevels();
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            map->ResolveTerrainSeams();
            map->RemoveCliffsOverRamps();
            for (int t = -halfWidth; t <= halfWidth; ++t)
            for (int n = 1; n <= 4; ++n)
            {
                const MapCell* c = map->GetCellAt(x + nx * n - ny * t, y + ny * n + nx * t);
                Check(c && c->Level == topLevel - n && c->SlopeIndex != 0,
                      "slope survives cliff placement and repair");
            }
            for (int sign : { -1, 1 })
            {
                int facade = 0;
                for (int t = 2; t <= 8; ++t)
                for (int n = -2; n <= 4; ++n)
                {
                    const MapCell* c = map->GetCellAt(x + nx * n - ny * t * sign,
                                                      y + ny * n + nx * t * sign);
                    if (c && c->IsoTileTypeIndex >= map->shoreTileIndex_
                        && c->IsoTileTypeIndex < map->shoreTileIndex_ + 40)
                        ++facade;
                }
                Check(facade > 0, "both ramp flanks retain cliff facades");
            }
            struct RampCell { MapCell* cell; int tile, height, level, slope; };
            std::vector<RampCell> protectedRamp;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                const int n = (cx - x) * nx + (cy - y) * ny;
                const int t = -(cx - x) * ny + (cy - y) * nx;
                if (n >= -1 && n <= 6 && std::abs(t) <= 4 && map->IsBigRampPiece(c))
                    protectedRamp.push_back({ c, c->IsoTileTypeIndex, c->Height, c->Level, c->SlopeIndex });
            });
            map->MarkHillProtection();
            for (int heightDelta : { 2, -2 })
            {
                map->BuildElevationGrid();
                ForCells(*map, [&](MapCell*, int cx, int cy) {
                    *reinterpret_cast<double*>(map->workCells_[cx + map->size_.workSide * cy].data + 2)
                        = static_cast<double>(heightDelta);
                });
                map->ApplyElevationLevels();
                map->FinalizeElevationSlopes();
                map->MergeSlopeBlocks();
            }
            for (const RampCell& c : protectedRamp)
                Check(c.cell->Level == c.level && c.cell->IsoTileTypeIndex == c.tile
                    && c.cell->Height == c.height && c.cell->SlopeIndex == c.slope,
                    "ordinary hill propagation preserves ramp band, end pieces and entrances");
            CheckHeightRange(*map);
            std::printf("ramp theater=%d direction=%d auto=%d top=%d width=%d made=%d ends=%d\n",
                        theater, direction, automatic, topLevel, span - 5, made, endPieces);
        }
    }

    void Plateaus()
    {
        std::set<uint64_t> layouts;
        std::set<int> terraceWidths;
        for (uint32_t seed : { 1u, 7u, 42u, 123u, 2026u, 987654u })
        {
            uint64_t first = 0;
            for (int repeat = 0; repeat < 2; ++repeat)
            {
                auto map = std::make_unique<RandomMapGenerator>();
                Prepare(*map, seed);
                map->NormalizeTerrainDatum();
                const R250Random rngBefore = map->RNG();
                map->BuildCliffPlateaus();
                map->SmoothCliffShape();
                map->TrimUnwallableCliffRim();
                map->EnforceMaxLevelStep();
                ForCells(*map, [&](MapCell* c, int x, int y) {
                    if (c->Level < 4 || c->Level > 8) return;
                    const int dx[4]={1,0,-1,0}, dy[4]={0,1,0,-1};
                    for (int d=0;d<4;++d)
                    {
                        const MapCell* low=map->GetCellAt(x-dx[d],y-dy[d]);
                        if (!low || low->Level!=c->Level-4) continue;
                        for (int width=1;width<=24;++width)
                        {
                            const MapCell* next=map->GetCellAt(x+dx[d]*width,y+dy[d]*width);
                            if (!next || next->Level!=c->Level)
                            {
                                if (next && next->Level==c->Level+4) terraceWidths.insert(width);
                                break;
                            }
                        }
                    }
                });
                R250Random expected = rngBefore;
                R250Random actual = map->RNG();
                Check(expected.Next() == actual.Next(), "shaping does not consume map RNG");
                map->FinalTerrainAudit();
                const auto& st = map->GetTerrainAuditStats();
                Check(st.plateauBlocks >= 4, "at least four independent plateaus on open map");
                Check(st.levelStepOver4 == 0, "all terrace edges are one cliff level");
                int longestStraight = 0, thinTeeth = 0;
                ForCells(*map, [&](MapCell* c, int x, int y) {
                    if (c->Level <= map->baseLevel_) return;
                    int neighbors = 0;
                    const int dx[4]={1,0,-1,0}, dy[4]={0,1,0,-1};
                    for (int d=0; d<4; ++d)
                    {
                        const MapCell* n=map->GetCellAt(x+dx[d],y+dy[d]);
                        if (n && n->Level>=c->Level) ++neighbors;
                        if (n && n->Level>=c->Level) continue;
                        int length=0;
                        while (length<map->size_.workSide)
                        {
                            const int cx=x-dy[d]*length, cy=y+dx[d]*length;
                            const MapCell* a=map->GetCellAt(cx,cy);
                            const MapCell* b=map->GetCellAt(cx+dx[d],cy+dy[d]);
                            if (!a || a->Level<c->Level || (b && b->Level>=c->Level)) break;
                            ++length;
                        }
                        longestStraight=(std::max)(longestStraight,length);
                    }
                    if (neighbors<=1) ++thinTeeth;
                });
                Check(longestStraight<=24, "no new plateau contains an axis-aligned straight cliff longer than twenty-four cells");
                Check(thinTeeth==0, "contour perturbation creates no isolated one-cell teeth");
                Check(st.cliffContourEdges>0 && st.cliffContourTurns*100<st.cliffContourEdges*75,
                      "contour curvature stays below checkerboard zigzag density");
                if (repeat==0) std::printf("contour seed=%u longest=%d teeth=%d turns-per100=%d stair=%d\n", seed,
                    longestStraight,thinTeeth,100*st.cliffContourTurns/(std::max)(1,st.cliffContourEdges),
                    st.longestStairRun);
                Check(st.longestStairRun <= 16,
                      "no unbroken corner staircase longer than sixteen pieces");
                Check(st.cliffContourTurns > st.cliffContourBends,
                      "plateaus include diagonal segments instead of only rectangular outlines");
                int maxLevel = 4;
                ForCells(*map, [&](MapCell* c, int, int) {
                    maxLevel = (std::max)(maxLevel, c->Level);
                });
                Check(maxLevel == 12, "three cliff levels fit within twelve");
                CheckHeightRange(*map);
                bool levels[13] = {};
                ForCells(*map, [&](MapCell* c, int, int) {
                    if (c->Level >= 0 && c->Level <= 12) levels[c->Level] = true;
                });
                Check(levels[0] && levels[4] && levels[8] && levels[12],
                      "lowest cliff level is used as well as upper terraces");
                Check(st.cliffContourTurns > st.plateauBlocks * 4,
                      "plateau outlines are not just rectangles");
                const uint64_t hash = Fingerprint(*map);
                if (repeat == 0)
                {
                    first = hash;
                    layouts.insert(hash);
                    std::printf("plateau seed=%u blocks=%d high=%d max=%d\n",
                                seed, st.plateauBlocks, st.highCells, maxLevel);
                }
                else
                    Check(hash == first, "same seed produces identical terrain");
            }
        }
        Check(layouts.size() >= 5, "different seeds produce different plateau layouts");
        Check(terraceWidths.size() >= 5 && *terraceWidths.begin() < 8 && *terraceWidths.rbegin() > 11,
              "terrace separation includes close and wide sections rather than fixed concentric rings");
    }

    // ---- [Phase1] 悬崖密度滑块与面积缩放 ---------------------------------
    void CliffDensityAndScale()
    {
        // density 0：整条悬崖链（含原版跨地图悬崖）都不跑，纯平地。
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Check(map->GenerateMapBody(Config(2026, 0, 0)), "density-0 map init");
            map->InitRegions();
            map->MakeRegions();
            map->FinalTerrainAudit();
            const auto& st = map->GetTerrainAuditStats();
            Check(st.cliffCells == 0, "cliff density zero leaves no cliff pieces");
            Check(st.plateauBlocks == 0, "cliff density zero raises no plateaus");
            Check(st.levelStepOver4 == 0, "cliff density zero keeps the field flat");
        }
        // 面积缩放：同 seed、同密度，4 倍面积至少两倍台地数。
        auto countBlocks = [this](uint32_t seed, int width, int height)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(seed);
            cfg.overrideMapWidth = width;
            cfg.overrideMapHeight = height;
            if (!map->GenerateMapBody(cfg))
                return -1;
            map->NormalizeTerrainDatum();
            map->BuildCliffPlateaus();
            map->SmoothCliffShape();
            map->TrimUnwallableCliffRim();
            map->EnforceMaxLevelStep();
            map->FinalTerrainAudit();
            return map->GetTerrainAuditStats().plateauBlocks;
        };
        const int blocksSmall = countBlocks(2026, 90, 90);
        const int blocksLarge = countBlocks(2026, 180, 180);
        Check(blocksSmall >= 4, "baseline ninety-by-ninety map keeps its massif count");
        Check(blocksLarge >= blocksSmall * 2,
              "quadrupling the map area at least doubles the massif count");
        std::printf("scale blocks(90x90)=%d blocks(180x180)=%d\n", blocksSmall, blocksLarge);
    }

    // ---- [Phase1] 水量滑块配额 -------------------------------------------
    void WaterQuota()
    {
        auto waterCellsAt = [&](int water, uint32_t seed)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Check(map->GenerateMapBody(Config(seed, 0, 50, water)), "water map init");
            // 与 CMapGenBridge::Run 的分派一致：3/4 且水量非零才走特殊水域；
            // 水量为零时保持 GenerateMapBody 的纯平地，不调用任何造水阶段。
            if (water > 0)
                map->GenerateSpecialTerrain();
            map->FinalTerrainAudit();
            return map->GetTerrainAuditStats().waterCells;
        };
        const int none = waterCellsAt(0, 2026);
        const int low = waterCellsAt(30, 2026);
        const int high = waterCellsAt(100, 2026);
        const int highRepeat = waterCellsAt(100, 2026);
        Check(none == 0, "water slider zero produces a completely dry map");
        Check(low > 0, "a small water quota still carves some water");
        Check(high > low, "the highest quota leaves more water than a low quota");
        Check(high == highRepeat, "water quota generation is reproducible");
        std::printf("water none=%d low=%d high=%d\n", none, low, high);
        for (uint32_t seed : {1u, 7u, 42u, 123u, 2026u, 987654u})
        for (int theater = 0; theater < 2; ++theater)
        {
            int previous = 0;
            for (int water : {30, 60, 100})
            {
                auto map = std::make_unique<RandomMapGenerator>();
                auto cfg = Config(seed, theater, 50, water);
                cfg.landType = theater ? RmLandType::Inland : RmLandType::Mountainous;
                Check(map->GenerateMapBody(cfg), "water coverage map init");
                map->GenerateSpecialTerrain();
                int total = 0, wet = 0;
                ForCells(*map, [&](MapCell* c, int, int) {
                    ++total;
                    if (map->IsWaterTile(c)) ++wet;
                });
                Check(wet * 100 >= total * water / 5,
                      "water slider reaches at least eighty percent of coverage target");
                Check(wet > previous, "water coverage rises across low medium and maximum settings");
                Check(map->baseLevel_ == 4, "river does not raise all surrounding land into a parallel canyon");
                previous = wet;
                std::printf("coverage seed=%u theater=%d slider=%d wet=%d total=%d\n",
                            seed, theater, water, wet, total);
            }
        }
        for (uint32_t seed : {1u, 7u, 42u, 2026u})
        {
            int areas[2] = {};
            for (int index = 0; index < 2; ++index)
            {
                auto map = std::make_unique<RandomMapGenerator>();
                Check(map->GenerateMapBody(Config(seed, 0, 50, index ? 100 : 30)), "lake size fixture init");
                ++map->genCode_;
                int start = 0;
                Check(map->GenerateLake(&start, index ? 700 : 250), "specified-size lake grows successfully");
                ForCells(*map, [&](MapCell* c, int, int) { if (map->IsWaterTile(c)) ++areas[index]; });
            }
            Check(areas[1] > areas[0] * 2, "larger lake target increases area rather than just lake count");
        }
    }

    void CliffDirectionRegressions()
    {
        for (int theater = 0; theater < 2; ++theater)
        for (int obstacle : {0, 1})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [](MapCell* c, int, int) {
                c->Level = 4; c->IsoTileTypeIndex = 0; c->Height = 0; c->SlopeIndex = 0;
            });
            map->GetCellAt(x, y - 1)->Level = 8;
            map->GetCellAt(x + 1, y - 1)->Level = 8;
            MapCell* blocked = map->GetCellAt(x + 1, y + 1);
            const int blockedTile = obstacle ? map->shorePieces_ : map->waterTileIndex_;
            blocked->IsoTileTypeIndex = blockedTile;
            Check(map->CliffMask(map->GetCellAt(x, y)) == 129, "front cliff fixture mask");
            Check(map->PlaceCliffPiece(map->GetCellAt(x, y), -1), "front cliff near water places");
            Check(map->GetCellAt(x, y)->IsoTileTypeIndex == map->shoreTileIndex_ + 38,
                  "blocked north-facing cliff retains north corner rather than east back face");
            Check(blocked->IsoTileTypeIndex == blockedTile, "directional fallback preserves water and shore");

            MapCell* corner = map->GetCellAt(x + 10, y);
            for (int slot : {1, 23, 35})
            {
                corner->IsoTileTypeIndex = map->shoreTileIndex_ + 33;
                corner->Level = 8;
                map->cliffStamps_.clear();
                map->cliffStamps_.push_back({static_cast<int16_t>(x + 10), static_cast<int16_t>(y),
                    static_cast<int16_t>(x + 10), static_cast<int16_t>(y),
                    static_cast<uint8_t>(slot), 0, 4, 1});
                map->cliffStamps_.push_back({static_cast<int16_t>(x + 10), static_cast<int16_t>(y),
                    static_cast<int16_t>(x + 11), static_cast<int16_t>(y),
                    static_cast<uint8_t>(slot), 1, 4, 0});
                map->RepairCliffPieces();
                Check(corner->IsoTileTypeIndex == map->shoreTileIndex_ + 33,
                      "repair of an old strip cannot replace a newer corner from another variant group");
            }
            Check(map->CliffSingleSlot(23) == 26 && map->CliffSingleSlot(35) == 38
                && map->CliffSingleSlot(5) == 39 && map->CliffSingleSlot(15) == 40,
                "single-cell fallback distinguishes all four wall directions");
        }
    }

    void CoastCliffPlacement()
    {
        for (int theater = 0; theater < 2; ++theater)
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            const IsoFootprint* fp = map->FootprintForTile(map->shoreTileIndex_ + 3);
            Check(fp && fp->w > 1 && fp->h > 1, "multi-cell cliff fixture");
            if (!fp) continue;
            MapCell* blocked = map->GetCellAt(x + 1, y + 1);
            for (int tile : { map->waterTileIndex_, map->shorePieces_, map->slopeSetPiecesIndex_ })
            {
                ForCells(*map, [](MapCell* c, int, int) {
                    c->IsoTileTypeIndex = 0; c->Level = 4; c->Height = 0;
                });
                blocked->IsoTileTypeIndex = tile;
                const uint64_t before = Fingerprint(*map);
                map->currentBuildingType_ = map->shoreTileIndex_ + 3;
                map->SetFoundationCenter(CellStruct{ static_cast<int16_t>(x), static_cast<int16_t>(y) });
                bool placed = true;
                Check(!map->PlaceIsoTile(0, 0, 4, -1, &placed, 0) && !placed,
                      "cliff overlapping water, shore or ramp is rejected");
                Check(Fingerprint(*map) == before, "rejected cliff placement is atomic");
            }
            blocked->IsoTileTypeIndex = 0;
            MapCell* adjacentShore = map->GetCellAt(x - 1, y);
            adjacentShore->IsoTileTypeIndex = map->shorePieces_;
            bool placed = false;
            Check(map->PlaceIsoTile(0, 0, 4, -1, &placed, 0) && placed,
                  "non-overlapping cliff may be adjacent to shore");
            Check(adjacentShore->IsoTileTypeIndex == map->shorePieces_, "adjacent shore preserved");
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial == 0, "complete cliff footprint passes audit");
            blocked->IsoTileTypeIndex = 0;
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial > 0, "missing cliff cell is detected without stamp history");
        }
    }

    void InitialCliffLayout()
    {
        for (int ground : {0, 4, 8})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            ForCells(*map, [&](MapCell* c, int, int) { c->Level = ground; });
            std::vector<std::pair<MapCell*, int>> bad, straight;
            ForCells(*map, [&](MapCell* c, int cx, int cy) {
                if (cx < x || cy < y) bad.emplace_back(c, ground + 4);
                if (cy < y) straight.emplace_back(c, ground + 4);
            });
            const uint64_t before = Fingerprint(*map);
            const R250Random rngBefore = map->RNG();
            Check(!map->CliffLayoutFits(bad), "initial front-wall intersection is rejected before terrain is raised");
            Check(map->CliffLayoutFits(straight), "a straight cliff boundary remains a valid initial layout");
            for (int horizontal : {2, 3})
            for (int vertical : {2, 3})
            {
                std::vector<std::pair<MapCell*, int>> bend;
                for (int dy = -2; dy < vertical; ++dy)
                for (int dx = -2; dx < horizontal; ++dx)
                    if (dx < 0 || dy < 0)
                        bend.emplace_back(map->GetCellAt(x + dx, y + dy), ground + 4);
                Check(map->CliffLayoutFits(bend) == (horizontal == 2 && vertical == 2),
                      "initial geometry rejects unequal two-by-three front arms but keeps compact short bends");
            }
            Check(Fingerprint(*map) == before, "layout rejection leaves every terrain cell unchanged");
            R250Random expected = rngBefore, actual = map->RNG();
            Check(expected.Next() == actual.Next(), "initial layout validation consumes no map RNG");
        }
    }

    void PlateauWidth()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        const int x = map->size_.mapWidth, y = map->size_.mapHeight;
        for (int neck : {1, 2, 7})
        {
            std::vector<std::pair<MapCell*, int>> proposed;
            for (int dy = -7; dy <= 7; ++dy)
            for (int dx = -20; dx <= 20; ++dx)
                if (std::abs(dx) >= 6 || (dy >= -neck / 2 && dy < (neck + 1) / 2))
                    proposed.emplace_back(map->GetCellAt(x + dx, y + dy), 4);
            const uint64_t before = Fingerprint(*map);
            Check(map->PlateauWidthFits(proposed) == (neck == 7),
                  "plateau generation rejects thin necks but retains broad connected platforms");
            Check(Fingerprint(*map) == before, "width rejection does not alter terrain or paint replacement tiles");
        }
        for (int inner : {9, 16})
        {
            std::vector<std::pair<MapCell*, int>> arc;
            for (int dy = -18; dy <= 18; ++dy)
            for (int dx = -18; dx <= 18; ++dx)
            {
                const int radius2 = dx * dx + dy * dy;
                if (radius2 <= 18 * 18 && radius2 >= inner * inner && dx <= 8)
                    arc.emplace_back(map->GetCellAt(x + dx, y + dy), 4);
            }
            Check(map->PlateauWidthFits(arc) == (inner == 9),
                  "wide crescent remains available while a two-cell crescent is rejected before placement");
        }
    }

    void CliffFootOverlap()
    {
        for (int theater = 0; theater < 2; ++theater)
        for (int mark : {-1, 0, 1})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            const int frontTile = map->shoreTileIndex_ + 5;
            MapCell* shared = map->GetCellAt(x, y + 1);
            shared->IsoTileTypeIndex = map->shoreTileIndex_ + 11;
            shared->Level = 0;
            shared->Height = 0;
            map->WorkAt(x, y + 1).data[14] = mark;
            map->currentBuildingType_ = frontTile;
            map->SetFoundationCenter({static_cast<int16_t>(x), static_cast<int16_t>(y)});
            bool placed = false;
            Check(map->PlaceIsoTile(0, 0, 0, -1, &placed, 0) && placed,
                  "front wall completes when its first foot is occupied by another cliff");
            const MapCell* last = map->GetCellAt(x + 1, y + 1);
            Check(last->IsoTileTypeIndex == frontTile && last->Height == 3 && last->Level == 0,
                  "last front-wall subtile is stamped after overlapping first foot");
            Check(shared->IsoTileTypeIndex == map->shoreTileIndex_ + 11 && shared->Height == 0,
                  "overlapping cliff foot artwork is preserved");
            Check(map->cliffStamps_.size() == 4, "every footprint cell has a stamp result after overlap");
            map->RepairCliffPieces();
            Check(map->GetCellAt(x, y)->IsoTileTypeIndex == frontTile,
                  "compatible cliff-foot overlap does not replace front wall with corner cap");
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial == 0, "overlapping front wall has no missing subtiles");

            shared->IsoTileTypeIndex = map->shorePieces_;
            const uint64_t before = Fingerprint(*map);
            placed = true;
            Check(!map->PlaceIsoTile(0, 0, 0, -1, &placed, 0) && !placed,
                  "shore is not mistaken for a compatible cliff-foot overlap");
            Check(Fingerprint(*map) == before, "rejected shore overlap remains atomic");
        }
    }

    void SurvivingCliffColumns()
    {
        for (int theater = 0; theater < 2; ++theater)
        for (int slot : {5, 6, 7})
        for (int base : {0, 4, 8})
        for (int blocked : {0, 1})
        for (int stage : {0, 1, 2})
        {
            if (stage == 2 && base == 0) continue;
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42, theater);
            const int x = map->size_.mapWidth, y = map->size_.mapHeight;
            const int tile = map->shoreTileIndex_ + slot - 1;
            ForCells(*map, [&](MapCell* c, int, int) {
                c->Level = base; c->IsoTileTypeIndex = 0; c->Height = 0; c->SlopeIndex = 0;
            });
            for (int dx = -3; dx <= 4; ++dx)
                map->GetCellAt(x + dx, y - 1)->Level = base + 4;
            map->GetCellAt(x - 1, y)->Level = base + 4;
            map->GetCellAt(x + 2, y)->Level = base + 4;
            const int survivor = 1 - blocked;
            const int rampTile = map->slopeSetPiecesIndex_;
            for (int row = 0; row < 2; ++row)
            for (int col = 0; col < 2; ++col)
            {
                auto* c = map->GetCellAt(x + col, y + row);
                if (stage != 0)
                {
                    c->IsoTileTypeIndex = tile;
                    c->Height = static_cast<uint8_t>(col + row * 2);
                    c->Level = base + (row ? 0 : 4);
                }
                if (col == blocked && (stage != 2 || row == 1))
                {
                    c->IsoTileTypeIndex = rampTile;
                    c->Height = 0;
                    c->Level = base;
                }
                if (stage == 1)
                    map->cliffStamps_.push_back({static_cast<int16_t>(x), static_cast<int16_t>(y),
                        static_cast<int16_t>(x + col), static_cast<int16_t>(y + row),
                        static_cast<uint8_t>(slot), static_cast<uint8_t>(col + row * 2),
                        static_cast<int8_t>(row ? 0 : 4), static_cast<uint8_t>(col != blocked)});
            }
            if (stage == 0)
                Check(map->TrimCliffPieceForRamp(map->GetCellAt(x, y), slot) == 2,
                      "ramp trim retains exactly one complete diagonal wall strip");
            else if (stage == 1)
                map->RepairCliffPieces();
            else
            {
                Check(map->IsCliffWallRiding(x + blocked, y, base + 4),
                      "final cleanup fixture has a wall over the low ramp body");
                Check(!map->IsCliffWallRiding(x + survivor, y, base + 4),
                      "final cleanup fixture preserves the neighboring wall");
                map->RemoveCliffsOverRamps();
                Check(map->GetCellAt(x + blocked, y)->Level == base,
                      "removing the riding wall restores its ground height");
            }
            const auto* top = map->GetCellAt(x + survivor, y);
            const auto* foot = map->GetCellAt(x + survivor, y + 1);
            Check(top->IsoTileTypeIndex == map->shoreTileIndex_ + 7 && top->Height == 0
                && top->Level == base + 4 && foot->IsoTileTypeIndex == top->IsoTileTypeIndex
                && foot->Height == 1 && foot->Level == base,
                "either surviving side retains C8 diagonal artwork rather than C39 and a flat cap");
            Check(map->GetCellAt(x + blocked, y + 1)->IsoTileTypeIndex == rampTile,
                  "surviving column repair never overwrites the adjacent ramp");
            CheckHeightRange(*map);
        }
    }

    void RampCliffDirection()
    {
        auto map = std::make_unique<RandomMapGenerator>();
        auto cfg = Config(3156527215u, 0, 100, 40);
        cfg.global = map->RollGlobalOptions(783600671u);
        cfg.randomSeed = static_cast<uint32_t>(cfg.global.seed04C);
        cfg.global.cliffDensity = 100;
        cfg.global.waterAmount = cfg.waterAmount = 40;
        cfg.overrideMapWidth = 100;
        cfg.overrideMapHeight = 150;
        cfg.landType = RmLandType::Inland;
        LoadTheaterFixture(*map, 0);
        Check(map->GenerateMapBody(cfg), "reported rectangular cliff fixture initializes");
        LoadRampAttrs(*map);
        map->GenerateSpecialTerrain();
        map->DecorateWaterTiles();
        auto trace = [&](const char* stage) {
            std::printf("direction134 %s\n", stage);
            for (int y = 118; y <= 124; ++y)
            {
                for (int x = 131; x <= 137; ++x)
                {
                    const auto* c = map->GetCellAt(x, y);
                    std::printf(" (%d,%d)=%d/%d/%d/%d", x, y,
                        c->Level, c->IsoTileTypeIndex, c->Height, c->SlopeIndex);
                }
                std::printf("\n");
            }
        };
        map->InitRegions();
        map->PlaceLowBridges();
        map->RebuildRegionBodies();
        map->NormalizeTerrainDatum();
        map->BuildCliffPlateaus();
        map->SmoothCliffShape();
        map->TrimUnwallableCliffRim();
        map->EnforceMaxLevelStep();
        map->ReseedRegions();
        map->ConnectRegions();
        map->FixCliffLevels();
        map->EnsurePlateauReachability();
        trace("height");
        map->PlaceCliffs();
        trace("placed");
        map->CorrectCliffTiles();
        trace("corrected");
        map->RepairCliffPieces();
        trace("repaired");
        map->ResolveTerrainSeams();
        map->FillGreenPlaceholders();
        trace("regions");
        map->CreateHills();
        trace("hills");
    }

    void CoastClearance()
    {
        for (int fixture : {0, 1})
        for (int theater = 0; theater < 2; ++theater)
        for (RmLandType land : {RmLandType::Inland, RmLandType::Mountainous})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            auto cfg = Config(fixture ? 4194877831u : 3477447095u, theater, 100, 40);
            cfg.global = map->RollGlobalOptions(fixture ? 781845687u : 773178343u);
            cfg.randomSeed = static_cast<uint32_t>(cfg.global.seed04C);
            cfg.global.cliffDensity = 100;
            cfg.global.waterAmount = cfg.waterAmount = 40;
            cfg.overrideMapWidth = cfg.overrideMapHeight = 80;
            cfg.landType = land;
            LoadTheaterFixture(*map, theater);
            Check(map->GenerateMapBody(cfg), "reported eighty-by-eighty coastal cliff fixture initializes");
            LoadRampAttrs(*map);
            map->GenerateSpecialTerrain();
            map->DecorateWaterTiles();
            const int initialDatum = map->baseLevel_;
            struct CoastCell { MapCell* cell; int tile, height, level; };
            std::vector<CoastCell> coast;
            ForCells(*map, [&](MapCell* c, int, int) {
                if (map->IsWaterTile(c) || map->IsShoreTile(c))
                    coast.push_back({c, c->IsoTileTypeIndex, c->Height, c->Level});
            });
            Check(!coast.empty(), "reported fixture contains water and shore");
            auto inspect = [&](const char* stage) {
                int nearHigh = 0, gaps = 0;
                ForCells(*map, [&](MapCell* c, int x, int y) {
                    if (map->IsWaterTile(c) || map->IsShoreTile(c) || map->IsCliffFamilyTile(c)
                        || map->IsRampArtCell(c)) return;
                    bool nearCoast = false;
                    for (int dy = -2; dy <= 2; ++dy)
                    for (int dx = -2; dx <= 2; ++dx)
                    {
                        const MapCell* n = map->GetCellAt(x + dx, y + dy);
                        if (n && (map->IsWaterTile(n) || map->IsShoreTile(n))
                            && c->Level >= n->Level + 4) nearCoast = true;
                    }
                    if (!nearCoast) return;
                    ++nearHigh;
                    const int dx[4] = {1,0,-1,0}, dy[4] = {0,1,0,-1};
                    for (int d = 0; d < 4; ++d)
                    {
                        const MapCell* n = map->GetCellAt(x + dx[d], y + dy[d]);
                        if (n && c->Level >= n->Level + 4 && !map->IsCliffFamilyTile(n)
                            && !map->IsRampArtCell(n))
                        {
                            if (gaps < 5) std::printf("coast gap %s (%d,%d) L%d/t%d -> L%d/t%d\n",
                                stage, x, y, c->Level, c->IsoTileTypeIndex, n->Level, n->IsoTileTypeIndex);
                            ++gaps;
                        }
                    }
                });
                std::printf("coast theater=%d land=%d stage=%s near-high=%d gaps=%d\n",
                            theater, static_cast<int>(land), stage, nearHigh, gaps);
                Check(nearHigh == 0, "coast apron has enough space for complete cliff footprints");
                return gaps;
            };
            map->InitRegions();
            map->MakeRegions();
            const std::vector<CellStruct> reportedPoints = fixture
                ? std::vector<CellStruct>{{104,122}, {39,81}, {81,39}}
                : std::vector<CellStruct>{{56,94}, {84,104}};
            for (const CellStruct pos : reportedPoints)
            {
                const auto* c = map->GetCellAt(pos.X, pos.Y);
                const bool arcPoint = fixture && (pos.X == 39 || pos.Y == 39);
                Check((arcPoint || c->Level == map->baseLevel_) && !map->IsCliffFamilyTile(c),
                      "reported invalid connection is never created, not covered with replacement cliff pieces");
                if (arcPoint)
                    for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        const auto* n = map->GetCellAt(pos.X + dx, pos.Y + dy);
                        Check(n && n->Level == c->Level && !map->IsCliffFamilyTile(n),
                              "reported arc neck is replaced by a supported flat interior rather than intersecting cliffs");
                    }
                std::printf("initial-layout point=(%d,%d) level=%d tile=%d\n",
                            pos.X, pos.Y, c->Level, c->IsoTileTypeIndex);
            }
            const int gaps = inspect("regions");
            map->FinalTerrainAudit();
            Check(map->terrainAudit_.cliffPartial == 0, "reported corner has no partial footprint before hills");
            Check(UnreachablePlateauCells(*map) == 0, "reported map keeps plateau exits after shoreline retreat");
            map->CreateHills();
            const int hillGaps = inspect("hills");
            for (const CoastCell& saved : coast)
                Check(saved.cell->IsoTileTypeIndex == saved.tile && saved.cell->Height == saved.height
                    && saved.cell->Level == saved.level - (initialDatum - map->baseLevel_),
                    "coast clearance preserves water and shore artwork and relative levels");
            map->FinalTerrainAudit();
            Check(gaps == 0 && hillGaps == 0, "reported wet dense map has no bare cliff drop beside shore");
            Check(map->terrainAudit_.cliffPartial == 0, "reported map retains complete cliff footprints");
            Check(map->terrainAudit_.cliffCells > 0, "shore clearance preserves cliffs away from water");
            CheckHeightRange(*map);
        }
    }

    void WaterPipeline()
    {
        for (int theater = 0; theater < 2; ++theater)
        for (uint32_t seed : { 7u, 42u, 2026u })
        {
            uint64_t first = 0;
            for (int repeat = 0; repeat < 2; ++repeat)
            {
                auto map = std::make_unique<RandomMapGenerator>();
                MapGenConfig cfg = Config(seed, theater);
                cfg.landType = theater ? RmLandType::Inland : RmLandType::Mountainous;
                cfg.global = map->RollGlobalOptions(seed);
                cfg.global.waterAmount = 35;
                cfg.waterAmount = 35;
                Check(map->GenerateMapBody(cfg), "wet map initialization");
                LoadRampAttrs(*map);
                map->GenerateSpecialTerrain();
                map->DecorateWaterTiles();
                const int datumBefore = map->baseLevel_;
                struct Protected { MapCell* cell; int tile, height, level; };
                std::vector<Protected> coast;
                ForCells(*map, [&](MapCell* c, int, int) {
                    if (map->IsWaterTile(c) || map->IsShoreTile(c))
                        coast.push_back(Protected{ c, c->IsoTileTypeIndex, c->Height, c->Level });
                });
                Check(!coast.empty(), "wet fixture contains shore or water");
                map->InitRegions();
                map->MakeRegions();
                for (const Protected& p : coast)
                    Check(p.cell->IsoTileTypeIndex == p.tile && p.cell->Height == p.height
                          && p.cell->Level == p.level - (datumBefore - map->baseLevel_), "region and cliff pipeline preserves relative water and shore heights");
                map->FinalTerrainAudit();
                const auto& st = map->GetTerrainAuditStats();
                Check(st.cliffPartial == 0, "wet pipeline has no incomplete cliff footprints");
                Check(st.waterCliffCells == 0, "no unsupported water cliff family");
                CheckHeightRange(*map);
                map->CreateHills();
                CheckHeightRange(*map);
                for (const Protected& p : coast)
                    Check(p.cell->IsoTileTypeIndex == p.tile && p.cell->Height == p.height
                          && p.cell->Level == p.level - (datumBefore - map->baseLevel_), "hill stage preserves water and shore after datum shift");
                const uint64_t hash = Fingerprint(*map);
                if (repeat == 0) first = hash;
                else Check(hash == first, "wet pipeline reproducible with both seeds fixed");
                std::printf("wet seed=%u theater=%d repeat=%d blocks=%d cliffs=%d partial=%d\n",
                            seed, theater, repeat, st.plateauBlocks, st.cliffCells, st.cliffPartial);
            }
        }
    }

    void HeightBudget()
    {
        for (int ground : { 0, 4, 8, 12 })
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, 42);
            map->baseLevel_ = ground;
            ForCells(*map, [&](MapCell* c, int, int) { c->Level = ground; });
            map->BuildCliffPlateaus();
            CheckHeightRange(*map);
            map->CreateHills();
            CheckHeightRange(*map);
        }
        auto map = std::make_unique<RandomMapGenerator>();
        Prepare(*map);
        const int x = map->size_.mapWidth, y = map->size_.mapHeight;
        MapCell* channel = map->GetCellAt(x, y);
        channel->Level = 4;
        channel->IsoTileTypeIndex = map->waterTileIndex_;
        ForCells(*map, [&](MapCell* c, int, int) { if (c != channel) c->Level = 8; });
        map->baseLevel_ = 8;
        map->NormalizeTerrainDatum();
        Check(channel->Level == 0 && map->baseLevel_ == 4, "canyon shift preserves four-level water-to-land drop");
        CheckHeightRange(*map);
        const uint64_t first = Fingerprint(*map);
        map->NormalizeTerrainDatum();
        Check(first == Fingerprint(*map), "datum normalization is idempotent");
    }

    void OriginalCliffs()
    {
        std::set<uint64_t> layouts;
        for (uint32_t seed : {1u, 7u, 42u, 123u})
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, seed);
            map->InitRegions();
            map->RebuildRegionBodies();
            map->NormalizeTerrainDatum();
            map->SmoothCliffShape();
            map->TrimUnwallableCliffRim();
            map->EnforceMaxLevelStep();
            int lowest = 100, highest = -1;
            ForCells(*map, [&](MapCell* c, int, int) {
                lowest = (std::min)(lowest, c->Level);
                highest = (std::max)(highest, c->Level);
            });
            Check(highest >= lowest + 4, "original region splitter produces cliffs without new massifs");
            map->ReseedRegions();
            map->ConnectRegions();
            int rampCells = 0;
            ForCells(*map, [&](MapCell* c, int, int) { if (map->IsBigRampPiece(c)) ++rampCells; });
            Check(rampCells > 0, "original region cliffs receive original ramp builders");
            map->FixCliffLevels();
            map->PlaceCliffs();
            map->CorrectCliffTiles();
            map->RepairCliffPieces();
            map->ResolveTerrainSeams();
            Check(UnreachablePlateauCells(*map) == 0, "original large cliffs have routes to external low ground");
            CheckHeightRange(*map);
            layouts.insert(Fingerprint(*map));
            std::printf("original seed=%u min=%d max=%d ramp-end-cells=%d\n", seed, lowest, highest, rampCells);
        }
        Check(layouts.size() == 4, "original cliff layouts vary with seed");
    }

    void RegionPipeline()
    {
        std::set<int> openingCounts;
        std::set<int> usedWidths;
        for (uint32_t seed : { 1u, 7u, 42u, 123u, 2026u, 987654u })
        {
            auto map = std::make_unique<RandomMapGenerator>();
            Prepare(*map, seed);
            map->InitRegions();
            map->MakeRegions();
            map->FinalTerrainAudit();
            const auto& st = map->GetTerrainAuditStats();
            Check(st.plateauBlocks >= 4, "region pipeline preserves independent plateaus");
            int ramps = 0, openings = 0;
            ForCells(*map, [&](MapCell* c, int, int) {
                if (c->SlopeIndex >= 1 && c->SlopeIndex <= 4) ++ramps;
                const int piece = c->IsoTileTypeIndex - map->slopeSetPiecesIndex_;
                if (piece != 0 && piece != 2 && piece != 4 && piece != 7) return;
                const auto& attrs = map->tileCellAttrs_[c->IsoTileTypeIndex];
                const auto first = std::find_if(attrs.begin(), attrs.end(), [](const TileCellAttr& a) { return a.hasFrame; });
                if (first == attrs.end() || c->Height != first - attrs.begin()) return;
                ++openings;
                const int width = attrs[0].cellsInX;
                const int ax = static_cast<int16_t>(c->MapCoords & 0xffff) - c->Height % width;
                const int ay = static_cast<int>(static_cast<uint32_t>(c->MapCoords) >> 16) - c->Height / width;
                const int offsets[4] = {0,2,4,7};
                const int other[4] = {1,3,5,8};
                for (int d = 0; d < 4; ++d)
                {
                    if (piece != offsets[d]) continue;
                    for (int span : {8,10,12})
                    {
                        const int bx = ax + (d == 0 ? span - 2 : d == 2 ? span - 2 : 0);
                        const int by = ay + (d == 1 ? -span + 2 : d == 3 ? span - 2 : 0);
                        const auto& endAttrs = map->tileCellAttrs_[map->slopeSetPiecesIndex_ + other[d]];
                        for (size_t sub = 0; sub < endAttrs.size(); ++sub)
                        {
                            if (!endAttrs[sub].hasFrame) continue;
                            const int ew = endAttrs[sub].cellsInX;
                            const MapCell* end = map->GetCellAt(bx + static_cast<int>(sub) % ew, by + static_cast<int>(sub) / ew);
                            if (end && end->IsoTileTypeIndex == map->slopeSetPiecesIndex_ + other[d]
                                && end->Height == static_cast<int>(sub)) usedWidths.insert(span - 5);
                            break;
                        }
                    }
                }
            });
            openingCounts.insert(openings);
            Check(openings >= 4 && openings * 16 <= st.cliffContourEdges,
                  "region pipeline ramp density respects actual cliff length");
            const int unreachable = UnreachablePlateauCells(*map);
            Check(unreachable == 0, "every plateau top has an outward path to base ground");
            Check(st.cliffPartial == 0, "open pipeline has no incomplete cliff footprints");
            CheckHeightRange(*map);
            struct SavedRamp { MapCell* cell; int level, tile, height, slope; };
            std::vector<SavedRamp> saved;
            ForCells(*map, [&](MapCell* c, int, int) {
                if (map->IsBigRampPiece(c))
                    saved.push_back({c, c->Level, c->IsoTileTypeIndex, c->Height, c->SlopeIndex});
            });
            struct Seam { MapCell* a; MapCell* b; int a0, a1, b0, b1; };
            std::vector<Seam> seams;
            ForCells(*map, [&](MapCell* c, int x, int y) {
                if (!map->IsBigRampPiece(c)) return;
                const auto* attr = map->TileCellAttrAt(c->IsoTileTypeIndex, c->Height);
                if (!attr || attr->terrainType != 13) return;
                const int dx[4] = {1,0,-1,0}, dy[4] = {0,1,0,-1};
                const int a[4][2] = {{1,2},{3,2},{0,3},{0,1}};
                const int b[4][2] = {{0,3},{0,1},{1,2},{3,2}};
                for (int d = 0; d < 4; ++d)
                {
                    MapCell* n = map->GetCellAt(x + dx[d], y + dy[d]);
                    if (!n || map->IsBigRampPiece(n) || !map->IsMorphableTile(n->IsoTileTypeIndex)) continue;
                    if (CornerHeight(c, a[d][0]) == CornerHeight(n, b[d][0])
                        && CornerHeight(c, a[d][1]) == CornerHeight(n, b[d][1]))
                        seams.push_back({c, n, a[d][0], a[d][1], b[d][0], b[d][1]});
                }
            });
            map->CreateHills();
            CheckHeightRange(*map);
            for (const Seam& seam : seams)
                Check(CornerHeight(seam.a, seam.a0) == CornerHeight(seam.b, seam.b0)
                    && CornerHeight(seam.a, seam.a1) == CornerHeight(seam.b, seam.b1),
                    "full hill pipeline preserves both endpoints of every legal ramp seam");
            for (const SavedRamp& r : saved)
                Check(r.cell->Level == r.level && r.cell->IsoTileTypeIndex == r.tile
                    && r.cell->Height == r.height && r.cell->SlopeIndex == r.slope,
                    "full hill stage preserves every carved ramp cell");
            std::printf("pipeline seed=%u blocks=%d openings=%d slope-cells=%d cliffs=%d unreachable=%d\n",
                        seed, st.plateauBlocks, openings, ramps, st.cliffCells, unreachable);
        }
        Check(openingCounts.size() > 1, "different seeds vary the number of ramp openings");
        Check(usedWidths.size() == 3, "generated maps use all three legal ramp widths");
    }
};

int wmain(int argc, wchar_t** argv)
{
    if (argc != 3)
        return 2;
    TerrainTests::rampDir = argv[2];
    RandomMapGenerator::s_gameIniDir = argv[1];
    RandomMapGenerator::s_bUseHostData = true;
    TerrainTests tests;
    char filter[64] = {};
    GetEnvironmentVariableA("RMG_TEST_CASE", filter, sizeof(filter));
    if (std::string(filter) == "ramp-cliff-direction")
    {
        tests.SurvivingCliffColumns();
        tests.RampCliffDirection();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "coast-clearance")
    {
        tests.InitialCliffLayout();
        tests.PlateauWidth();
        tests.CliffFootOverlap();
        tests.CoastClearance();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    if (std::string(filter) == "initial-integration")
    {
        tests.Plateaus();
        tests.CliffDensityAndScale();
        tests.OriginalCliffs();
        tests.RegionPipeline();
        tests.InitialCliffLayout();
        tests.PlateauWidth();
        tests.CoastClearance();
        tests.WaterPipeline();
        tests.HeightBudget();
        std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
        return TerrainTests::failures ? 1 : 0;
    }
    tests.ActualRampJoins();
    tests.RampWriteBounds();
    tests.RampCornerMask();
    tests.FailedRampLeavesCliffs();
    tests.LongCliffCoverage();
    tests.StraightRamps();
    tests.Plateaus();
    tests.CliffDensityAndScale();
    if (std::string(filter) != "cliffs")
        tests.WaterQuota();
    tests.OriginalCliffs();
    tests.RegionPipeline();
    tests.CoastCliffPlacement();
    tests.CliffDirectionRegressions();
    tests.InitialCliffLayout();
    tests.PlateauWidth();
    tests.CliffFootOverlap();
    tests.CoastClearance();
    tests.WaterPipeline();
    tests.HeightBudget();
    std::printf("Terrain tests: %d failure(s)\n", TerrainTests::failures);
    return TerrainTests::failures ? 1 : 0;
}
