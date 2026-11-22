# Historical cliff input

`838418484-cliff-input.txt` records the terrain immediately before cliff
stamping for UI seed `838418484`, Inland, 80×80, water 60, cliffs 100,
and vegetation 50. It uses the water generation behavior from the reported
map, before quota lakes were isolated from unrelated shore failures.
The snapshot was taken after `CliffPass` and `RepairCliffHeightfield`, before
`CaptureCliffGround`; it contains ground heights and existing water/ramp art,
without generated CliffSet walls or feet.

The first row is `mapWidth mapHeight baseLevel`. Remaining rows are sparse
`x y tile subtile level slope cliffEnabled` records. Unlisted legal cells have
tile, subtile, level and slope zero, with cliff placement enabled.

`HistoricalOverlapInput` replays all 6,194 records through cliff stamping and
repair, retaining the original assertions at `(108,59)` and `(118,54)`.
The four UI seeds also run the current complete generation pipeline. Keeping
the recorded input makes the original overlap regression independent of
changes to the earlier water generation stage.

`838492765-cliff-input.txt` uses the same map settings and sparse format,
with 5,065 records. It was captured after `CliffPass`, **before**
`RepairCliffHeightfield`. `HistoricalLongCliffInput` verifies the six
competing NW-facing corners near `(73,89)`, runs contour repair, and checks
that the surviving turns still have visible walls with exact footprints.


`838361234-ramp-corner.txt` is the actual previously generated ramp patch
from `(43,83)` through `(55,96)`, using the same record format. This is the
incorrect completed output shown in reference image 3, with C22 at `(48,88)`
and its foot at `(49,88)`. `RampCornerReference` verifies the image 4 repair:
C26 at `(48,88)`, C22 wall at `(49,88)`, and its foot at `(50,88)`. The ramp
subcells remain unchanged, the repair is idempotent, and the corrected
pieces survive cleanup and attribute recalculation at two terrain datums.

`838294875-ramp-seam.txt` preserves the completed direction-sensitive ramp
seam near `(86,93)`. `HistoricalStraightRampSeam` checks that C18 keeps both
its wall at `(85,93)` and foot at `(86,93)` through correction, recalculation
and cleanup at datums 0 and 4. These exact art checks and the C26/C22 corner
checks use saved patches because a change in ramp planning can move the
original ramp in a newly generated map. The complete current pipeline still
runs all four reported seeds and checks exact cliff ownership and heights.


`869003296-ramp-cap.txt` preserves the actual missing-cap ramp patch at
`(60,103)`: C22 and the ramp lip require C40 at the empty low cell. The
reference checks both absolute datums, the transposed C39 direction, exact
shared corner heights, unchanged ramps, idempotence and cleanup survival.

`862388203-frozen-terrain.txt`, `869183062-frozen-terrain.txt` and
`869380406-frozen-terrain.txt` freeze the old generator's heightfield directly
before `VaryCliffRuns`, with 100x150, water60 and cliffs100. They were captured
by replaying the previous production source with only that pass replaced by
a read-only capture. They are not reconstructed from a completed map.

Their first row is `mapWidth mapHeight baseLevel exitCount`, followed by
`exitCount` rows of reserved `x y` ramp exits. The remaining rows are complete
`x y tile subtile level slope cliffEnabled` cell records. `FrozenCliffRuns`
replays each identical input with and without the new pass, checks unchanged
water/shore/ramp art and complete resulting cliff pieces, and requires at
least a 25 percent reduction in twelve-edge windows dominated by alternating
short turns. This metric measures repetition, not visual quality by itself.
The generated `FlowQA/frozen-before` and `frozen-after` dumps compare the same
original cliffs; `height-before` and `height-after` retain the fields used by
the repetition metric. Separately, `CurrentFeedback` checks complete current
generation for all five recent UI seeds; its output must not be presented as
a repair of an old cliff merely because an old coordinate now looks different.


`869380406-art-input.txt` freezes the complete final terrain from the previous
verified production DLL, for the user's C1/C2, four-C12 and two ten-cell-strip
feedback (Inland, 100x150, water60, cliffs100). Its first row is
`mapWidth mapHeight baseLevel`; remaining rows are complete
`x y tile subtile level slope` records. Objects are excluded. This snapshot
is an artwork regression, distinct from the earlier pre-stamping heightfields.

`ArtVarietyReference` compares that exact old terrain with connected-path
refinement. It verifies larger legal corners, distinct variants across junction
caps, actual strip changes, unchanged ramp/water art, complete cliff pieces,
idempotence and an unchanged main random stream. The fallback that replaces
one two-cell tile with two single-cell tiles was removed: splitting art alone
does not constitute a change of contour.

`StraightContourRefinement` tests long straight elevation boundaries before
any cliff tiles are selected. `FrozenCliffRuns` also replays the actual saved
pre-stamping fields. The current contour pass tries inward and outward bends,
then removes repeated short stair turns. Water, reserved exits, cliff layout,
width and both sides' connectivity remain protected.

`LargeShoreReference` reuses the completed terrain to fit shores 41/42 plus
short connecting chains through the editor's INI ports. It independently
compares the set of exposed connection ports, validates complete sparse shore
and consumed sea images, reef/ramp/cliff protection, a sliding thirty-cell
spacing per landmark type, idempotence and unchanged RNG. Existing incomplete
shore pieces in the frozen old map are left untouched and are not relabeled
as new defects. Both theater resources use the same production algorithm;
material walkability tags can affect which ground patches admit a placement.


`869380406-coast-input.txt` freezes the actual completed terrain from the
previous installed DLL (SHA256 1FE863BFD9D69F1A7F6F7B6DFE6AD63CD464FDB5F20EF1B3BC9FF353CBF8E4BB),
Inland, 100x150, water60, cliffs100. Its header is `width height baseLevel`;
remaining rows are `x y tile subtile level slope`. This is the map containing
the three shore12 pieces at (28,85), the shore42 land-side gap near (47,71),
the overlapping shore36/22 at (52,64), and the actual four-piece 46 46 facade.

`CoastFeedbackReference` repairs that same final map, checks a two-cell shore
variant, closes the reported broken ports without new exposed endpoints,
preserves reefs and slopes, reduces partial shore images, and verifies
idempotence/RNG. It checks that (45,74), outside the neighbours of shore42's
occupied subframes, stays unchanged. Existing hill slopes in this final
snapshot are retained; prevention of their original placement is tested at
the hill stage instead of flattening one slope cell after the fact.

`CoastHillProtectionReference` regenerates the same map before hills twice,
restores the immediate beach strip to bare land for a material-independent
stress test, and verifies identical terrain fingerprints and RNG input. It
runs the exact old first-bare-neighbour rule and the new full-neighbour rule
through the real hill builders and final LAT/attribute/cleanup pipeline.
The old rule gives slope7 at (47,70) and 97 sloped beach cells; the new rule
keeps all 97 flat, with (47,70) sandy and (45,74) unreserved and unchanged.
Only neighbours of occupied TMP subframes count; no bounding-box fill or
second beach ring is allowed. Attribute refreshes must retain that sand.

`ConnectedStripMerging` exercises all four one-cell strip directions for
both cliff and shore families. `ArtVarietyReference` additionally rejects
ABAB facade words even when junction caps separate the visible pieces.


`869380406-pre-hills.bin` captures the old production generator's complete
state immediately before hills, including all cells, work cells, cached R250
Gaussian state, starts, terrain object names and decorative marks. It was
replayed directly from the source snapshots taken before the waterfall/LAT
changes, rather than reconstructed from a newly generated map. The capture
driver and original source copies are in `Release/WaterfallQA`. It is a local
Win32 fixture, with magic 0x57464831 and a checked RNG object size (1024).
No pointers are serialized; terrain names are length-prefixed strings.

`CoastHillProtectionReference` now loads that exact state twice. This preserves
the original shore42 at (47,70) after newly generated waterfalls change later
seed layouts. It restores the immediate beach strip to bare land to stress
protection independently of material, then runs the old and new hill rules.
The frozen state gives slope7 at (47,70) under the old rule and a flat beach
under the new rule; both retain the original (45,74) cell. The final beach now
uses normal LAT transitions instead of requiring every cell to be pure sand.

`BeachLATReference` verifies immediate LAT creation without an extra painted
ring. `LargeShoreReference` now checks a sliding 45-cell square per landmark.
`WaterfallReference` verifies four directions and interior widths 0/1/3/6 with
actual temperate and snow TMPs, complete shore/cliff cap joins, precise
subframe elevations, pipeline survival, and rejected-placement rollback.
`NaturalWaterfallReference` checks five real complete maps and a second pass
without extra placements. `WaterfallDeltaReference` checks the rollback of
four direction-specific delta attempts. Regular shoreline clearance tests
still reject bare height seams; only the verified waterfall compound may
place cliffs directly beside a lower shore.

## Waterfall outer joins (2026-10-26)

`15-waterfall-input.txt` and `869380406-waterfall-input.txt` were captured by
the saved, pre-fix river implementation after raising upstream terrain and
immediately before stamping the waterfall. The first row is map width,
height, base level, mouth x/y, family, interior width, low level and generation
code. Remaining rows store x/y, tile, subframe, elevation and slope.

`FrozenWaterfallJoins` loads the actual old terrain in both theaters. It checks
shore endpoints against the editor connection INI, complete touched images,
RNG preservation, downstream pipeline cliff ports, and isolated sea holes.
Snow remaps the corresponding green-ground tile; shore/water tile ordinals
in these inputs otherwise match. Work coordinates are restored before region
generation. The old/new replays start with the same RNG state, not a claim
that these text fixtures contain the original historical RNG cache.

Old source and replay tools are retained in `Release/WaterfallJoinQA`.
Both old examples reproduce six newly exposed bank ports; the old VFD example
also exposes ten nearby cliff ports. Updated temperate and snow replays close
all of them. `Baseline.log` contains expected assertion failures from the old
implementation and is not a regression result for the updated code.

`IslandSpacingAndBridgeEnds` checks atomic rejection inside the thirty-cell
island radius, distant island placement, both bridge directions, real beach
versus dry shore frames, stale cached attributes, and actual stamped endpoints.
`CurrentFeedback` also checks bridge endpoint terrain on its complete maps.

## Waterfall topology and free cap starts (2026-10-26)

`44359937-waterfall-regions.bin` and `44466421-waterfall-regions.bin` capture
the old production state after water generation and decoration, before
region initialization. The local Win32 format has magic 0x57545232, a checked
R250 size, base level, generation code, work-side length, delta eligibility,
full RNG state, all work cells and map cells, and protection marks. It has no
serialized pointers. The exact historical map and RNG state are restored for
the rest of the full generation pipeline.

The first scene exposes two disconnected cliff ports beyond the old cap
search radius and a misplaced lower wall foot at (195,160). The second scene
contains a closed four-piece high-only filler loop at (99,112); endpoint
matching alone cannot detect that error. `WaterfallTopologyFeedback` verifies
the repaired old scenes and the real final reported cells.

`WaterfallFlexibleCliffStarts` checks sixteen real-TMP combinations across
both theaters and all four waterfall directions. It requires direct one-cell
strips and direct turns, with no mandated two-cell straight cliff prefix.
The regular waterfall composition test now checks that construction leaves
cliff choice to the subsequent connection stage.

## Waterfall sides, nearby cliffs and big-ramp facade (2026-10-26)

`49074546-geometry-regions.bin`, `49297968-geometry-regions.bin` and
`49387281-geometry-regions.bin` freeze the real old pre-region work/map/R250
state using the same 0x57545232 local Win32 layout described above. Settings
are the UI seed mapping, temperate, inland, 100x150, water 60, cliffs 100 and
vegetation 50. The old complete output is retained in `Release/TerrainGeometryQA`.

`TerrainGeometryFeedback` checks both frozen replays and freshly generated
maps. Frozen assertions cover the three low holes near (175,200), the false
high cell at (176,188), the complete two-pair diagonal facade at (187,164),
and the merged high ground at (144,121). It preserves the real RAMP01 shoulder
and requires the low facade fillers; a high C34 at the reported cell alone
is insufficient to fix the historical black gap.

`BigRampDiagonalFacade` covers both theaters, the transposed RAMP04 version,
two elevation datums, occupied rejection, unchanged ramp frames, idempotence
and RNG preservation. `SparseBackCornerReference` requires all four sparse
C27/28/31/32 alternatives, complete real subframes and correct ordinary ground
in their unowned corner. `WaterfallWaterRandomness` uses complete single-cell
input water, builds all four waterfall orientations in both theaters, runs
the normal water pass and verifies varied complete water images while
preserving all non-water art.

The frozen inputs were captured after the old water decoration pass, so their
old uniform waterfall water is deliberately retained. Fresh generation and
the dedicated water test validate the new randomized water behavior.

## Ramp join feedback (49387281)

- `49387281-ramp-regions.txt`: exact full pre-hill terrain from the installed version; used for frozen repair, actual ramp footprint preservation, final-stage closure and both theaters.
- `49387281-ramp-joins.txt`: exact full final terrain corresponding to the three user screenshots. Kept as diagnosis evidence, not replaced by a new seed run.

## Dry land behind shore frames (3637062)

`3637062-shore-land.state` freezes the complete temperate 100x150 output,
water 50, cliffs 100, connectivity 56. Each row after the width/height/base
header stores x/y, tile, subframe, level, slope, protection lock and decorative
marks. The old layout has two `shore_land_side` errors at (37,88) and (38,88),
despite all shoreline ports matching. The frozen test repairs those exact two
water cells to shore sand, preserves all other terrain before LAT, and checks
the entire map again after sand LAT completion.

`AutonomousTerrainQA/3427848335-100x150.state` and
`AutonomousTerrainQA/203403867-100x150.state` retain newly discovered complete
map failures from exploration batches 4 and 5. The two
`950133585-80x80-regions.state` / `-hills.state` fixtures preserve overlapping
shore frames before final-stage cleanup. All four layouts are permanent
regressions, with protected-cell checks, negative checker controls and repair
replays. The registered autonomous sweep covers all six batches (24 maps).

## Shallow crossing shore orientation (1029474175)

The shallow crossing crop in `WadingFeedback/1029474175-crossing.state` retains
the original WBRDGE02 and its four shoreline mates. Several corners matched the
dry reference ports while turning their mixed edges back into the crossing.
The bridge test checks the frozen rejection and fresh narrow crossings on both
axes.

## Bare sand on the water side (38347937)

`38347937-water-sand.state` freezes the exact complete temperate 80x80 output,
water 100, cliffs 100 and connectivity 56, before the wet-side repair. Shore
refinement left bare sand/LAT diamonds at (66,23), (70,23) and (81,14). Every
shore port matched, but all four neighbours of each diamond were ordinary
water or wet shore frames, with no supporting dry bank.

`ShoreLAT38347937` requires the unified checker to reject all three cells as
`shore_sand_in_water`. It repairs those exact three cells to complete random
single-cell water images while preserving every other cell, all reef/shore
artwork, and locked objects. A locked negative control and an idempotence
assertion cover refused repairs. The independently regenerated full map must
also pass all hard constraints; its old coordinates alone are not evidence.

`VegetationOrdinarySlopes` uses the same density, seed and coordinates to
compare all eighteen real ordinary slope TMPs and twelve smooth variants
against default ground. Both the planting pass and final pruning must retain
the same tree population, positions and species policy.
