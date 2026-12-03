# MapGeneratorCli — command-line interface

`MapGeneratorCli.exe` writes one generated map per run. It can also render an
existing map. The WinForms application invokes it once per map to run a batch.

## Contents

- [Command line](#command-line)
- [DirectDraw rendering and regression](#directdraw-rendering-and-regression)
- [Line protocol](#line-protocol)
- [Exit codes](#exit-codes)
- [Examples](#examples)
- [Where the data comes from](#where-the-data-comes-from)
- [How a front end uses it](#how-a-front-end-uses-it)

## Command line

```
MapGeneratorCli [options]
```

| Option | Values | Default |
| --- | --- | --- |
| `--out <dir>` | output directory, created when missing | current directory |
| `--name`, `--label <file>` | file name inside `--out`; `.yrm`/`.map` appended when there is no extension | `rmg_<YYYYMMDD_HHMMSS>.<ext>` |
| `--type <single\|multi>` | `single` writes `.map`, `multi` writes `.yrm` | `multi` |
| `--land <name>` | `archipelago`, `continent`, `team-continent`, `inland`, `mountain` (also `mountainous`) | `continent` |
| `--theater <name>` | `temperate`, `snow` | `temperate` |
| `--time <name>` | `morning`, `afternoon`, `dusk`, `night` | 10% night, 40% morning or dusk, 50% afternoon |
| `--size <name>` | `small`, `medium`, `large`, `huge` | `medium` |
| `--width <n>`, `--height <n>` | full map dimensions (`[Map] Size`), overriding `--size`. Both must be at least 12 and their sum must be less than 512 | derived from `--size` |
| `--random-size` | With players, draw a uniform starting-area share from 10–40% of playable dry land and derive the dimensions from the seed, terrain, water density and starting areas. With zero players, use the seed to draw width and height independently and uniformly from 60 to 200 inclusive. | off |
| `--players <n>` | `0` … `8` | `2` |
| `--ore <name\|n>` | `low`, `medium`, `high`, `max`, or the slider's percent `0` … `100` | `medium` |
| `--water`, `--cliffs`, `--connectivity`, `--veg`, `--slopes`, `--roads`, `--highways <0…100>` | editor sliders; omitted = the value the seed rolled | rolled |
| `--surface-density <0…100>` | natural surface coverage and the logarithmic chance of a concrete patch at each start or tech building | `50` |
| `--wetness <0…100>` | relative frequency and mean area of dark grass and drier surface patches | `50` |
| `--terrain-wave <0…100>` | Integer cliff and shoreline variation. The midpoint reproduces the former default (`100`). Low values favor broad, quiet reaches. High values deepen selected bays and cliff shoulders during footprint planning. The high contour detail response above `50` is 30% stronger than in the previous version. Above `50`, sections of the same native contour can use the former full-wave guide, with more seeded sections offered at higher values. Those sections keep their original end ports and have to pass the usual terrain checks. Nominal native fitting gain is 0.30–1.00 for cliffs and 0.50–1.00 for water margins, reaching full gain at `50`. Sustained straight and circular fits become repair candidates from 54, 40 and 12 cells respectively. Ordinary hill relief and surface paint use their own controls. | `50` |
| `--tech <0\|1>` | tech buildings on or off | rolled |
| `--start-area <n>` | starting area in cells, raised to the 36-cell minimum when `--players` is not 0 | `400` |
| `--highway <n>` | shorthand for `--highways` | `50` |
| `--user-seed <n>` | one editor-style seed: derives both seeds below | |
| `--seed <n>` | 32-bit global seed; `0` means "one per run" | `0` |
| `--map-seed <n>` | 32-bit terrain seed; `0` is the retail constant | `0` |
| `--state <file>` | also write the renderer's `.state` dump | off |
| `--json <file>` | also write the report (audit issues, stats) | off |
| `--fa2-root <dir>` | FA2sp editor directory, containing `FAData.ini` and editor MIX files | executable directory |
| `--game-root <dir>` | game directory, containing the game MIX files and loose overrides | `[TS] Exe` in the editor's `FinalAlert.ini` |
| `--render-preview <file>` | render the generated map to the supplied `.jpg`, `.jpeg`, or `.png` path | off |
| `--render-map <map>` | render an existing map | off |
| `--render-output <file>` | output path for `--render-map` with a `.jpg`, `.jpeg`, or `.png` extension | beside the input map with the selected extension |
| `--render-format <jpg\|png>` | choose the format for a generated or existing map render. Also `--jpg` or `--png` | the supplied output extension, or `jpg` |
| `--render-size <full\|localsize>` | exported area, also selectable with `--render-full` / `--render-local` | `localsize` |
| `--emphasize-ore` | tint ore and gems | off |
| `--mark-players` | mark player starts | off |
| `--frame-mode` | framework terrain and bridge decks, with ore and player-region annotations | off |
| `--save-map` | accepted for the editor's call shape; the map is always written | |
| `--progress` | emit `PROGRESS` records | off |
| `--radar <png>` | also write the map preview to this path. The frame is the one FA2sp itself writes into a saved map (`FA2sp/Miscs/SaveMap.cpp`): `2 x width` by `height` pixels, tile radar colours mixed by cell height, overlay `RadarColor`, the default lighting and the start markers in red | off |
| `--help`, `--version` | | |

`--user-seed` is what the editor dialog does: one number in, the global and map
seeds derived from it, so the same seed produces the same map as FA2sp and as
the preview harness. `--seed` / `--map-seed` stay available for callers that
already have the pair.

Omitted sliders keep whatever `--seed` rolled. Every name-ish option is matched
case-insensitively.

## DirectDraw rendering and regression

JPEG exports use the FA2sp GDI+ quality setting of 80. Normal rendering
defaults to LocalSize and normal lighting. Choosing an extent or annotation
when generating also writes an image next to the map. `--render-format`
chooses the format and `--render-preview` sets the path. If both are supplied,
the extension must match the format.

Framework terrain uses the editor's `fa2extra_*.ini` overlays,
`NewMarbleMadness` assignments, TMP art and palettes. Bridge decks use
the game's art. Framework exports omit lighting, units, buildings, shadows
and other decorative objects. The renderer uses the generated footprints
stored in `[MapGeneratorPlayerRegions]`. For existing multiplayer maps with
waypoints, it uses the editor's 4×4 start areas.

Use `--render-format png` to export a lossless image. `--render-png <png>`
also accepts an explicit PNG path for `--render-map`. The optional
`--render-state <file>` replays the tile
variants and damaged-building fire frames captured in FA2sp.

The Lua function `capture_ddraw_render_state(path)` writes the state for the
currently loaded DirectDraw map. Export the reference PNG from that same
session using the editor's map renderer. Pass the map, reference and
state to `Tests/CheckDdrawRender.py` for an exact RGB comparison.
`--state` writes the generator's terrain inspection output.

## Line protocol

Standard output is UTF-8, one record per line, one record per tag. Records start
at column 0; values never span lines. A caller may ignore unknown tags.

| Record | Meaning |
| --- | --- |
| `MAPGEN <version>` | protocol banner, always the first line (currently `1`) |
| `PARAM k=v [k=v ...]` | parameters actually used; two `PARAM` records (choices and seeds) |
| `PROGRESS <percent>` | only with `--progress`, `0` … `100`, monotonic |
| `RADAR <path>` | only with `--radar`, after the frame was written |
| `OUT <path>` | the map file that was written |
| `TIMING generation-ms=<n>` | terrain generation time including retries and recovery |
| `FALLBACK mode=<mode> ... reason=<text>` | the map was saved after recovery. Includes the original rejection and the selected terrain seed, water, highway and starting area settings |
| `AREA visible=<n> land=<n> starts=<n> share=<0..1>` | playable diamond, dry land and starting area cell counts with the measured share. Emitted with `--random-size` and at least one player. |
| `SIZE target-share=<0..1>` | the uniform draw for the map with at least one player. Every dimension attempt uses this same draw. |
| `SIZE retry width=<n> height=<n>` | a dimension correction for random sizing, based on measured dry land or a capacity failure. An additional interpolation is available when two playable extents bracket the sampled share. The final extent is in `RESULT`. |
| `PREVIEW <path>` | generated map image was written |
| `RENDER <path>` | standalone render was written |
| `STATE <path>` | only with `--state`, after the dump was written |
| `REPORT <path>` | only with `--json`, after the report was written |
| `STATS k=v [k=v ...]` | terrain counters and error totals |
| `WARN <text>` | non-fatal problem |
| `WARN shore-quality code=<code> x=<x> y=<y> actual=<n> limit=<n> slot=<n>` | coastline style finding in a saved map, with its coordinates, measured value, and 1-based shoreline tile slot |
| `WARN cliff-quality code=<code> x=<x> y=<y> actual=<n> limit=<n> tile=<n>` | saved-map cliff advisory, including repeated art, long runs and sparse corner clearance |
| `WARN terrain-quality code=<code> x=<x> y=<y> actual=<n> limit=<n> tile=<n>` | any other saved-map terrain audit advisory, including missing beaches and route or access findings |
| `ERROR <text>` | a problem that stops the run |
| `RESULT ok ...` / `RESULT failed ...` | final record when the generator runs |

`STATS` keys:

| Key | Meaning |
| --- | --- |
| `cells` | map cells |
| `water`, `shore`, `cliff`, `ramp`, `watercliff`, `bare`, `high` | per-feature cell counts |
| `hard` | hard audit errors (must be `0` for a `RESULT ok`) |
| `fallback`, `seam`, `cliff-partial` | repair counters |

A successful `RESULT` carries `attempt`, `terrain` (`dry`, `inland-water`,
`ocean`), `water`, `width`, `height`, `fallback` and `exit=0`. The fallback modes
are `none`, `alternate-water`, `optional-highway`, `flat` and `smaller-starting-area`.
When smaller plots let every player fit on the current terrain, `FALLBACK`
reports the common area in `start-area`. A failed result carries `stage`,
`hard`, `exit=1` and a reason that runs to the end of the line.

Values are plain ASCII words, numbers, or paths. Paths are absolute when the
caller passed an absolute `--out`.

## Exit codes

| Code | Meaning |
| --- | --- |
| `0` | map written, `RESULT ok` |
| `1` | generation or save failed, `RESULT failed` |
| `2` | bad arguments or an unwritable output directory, `ERROR` |

## Examples

```bat
rem Generate and render a map in framework mode.
MapGeneratorCli --fa2-root D:\FA2sp --game-root D:\Yuri --out D:\maps ^
                --name example --user-seed 1689300408 --land inland --frame-mode

rem Render an existing map at full size.
MapGeneratorCli --fa2-root D:\FA2sp --game-root D:\Yuri ^
                --render-map D:\maps\example.yrm --render-size full ^
                --emphasize-ore --mark-players --render-format png ^
                --render-output D:\maps\full.png
```

## Where the data comes from

The CLI and GUI use the editor and the game directories. The editor's
configuration and framework resources come from its INIs and MIX archives.
Game rules, theater definitions, TMPs, palettes, SHPs and voxels resolve
through the game asset stack and FA2sp's configured additions. Standalone
generation uses game `rmgmd.ini` when present and built-in settings otherwise.
`CncVxlRenderText.dll` lives beside `MapGeneratorCli.exe`.

## The .state dump and the report

`--state out/map.state` writes the renderer's cell dump: one header line
(`map width`, `map height`, `base level`), then one line per cell:
`x y tile sub level ramp locked mark overlay overlayData`. Nothing else is in
the file, and nothing writes it unless asked — a release build of the tool has
no hidden frame capture.

`--json out/map.json` writes the derived seeds, parameters, generation time,
map metrics, terrain counters and the generator's audit. Each audit issue has a
`code`, `hard` flag and coordinates. When recovery saves the map, `fallback`
contains the rejected stage and reason along with the selected terrain settings.

When generation is rejected, the same paths gain a `-rejected` copy:
`map-rejected.state`, `map-rejected.audit.json` and `map-rejected.yrm`. Those are
the only files written on failure, and only when `--state` / `--json` were asked
for.

## How a front end uses it

Everything a launcher needs is in the records above: `PROGRESS` for a bar,
`PARAM` to show the settings actually used, `OUT` for the file, `STATS` for the
error counters, `RESULT` and `WARN`/`ERROR` for the outcome. Run it once per map;
the caller owns any batching (seeds, parallelism, retries).

The shipped `MapGeneratorGUI.exe` passes the configured editor and game
directories, and puts each batch's `.yrm`, render images and `.log` files in a
single timestamped directory. The GUI's `[Render] Format` INI setting selects
`jpg` (default) or `png`. Each log has the working directory, the complete CLI
command with the selected arguments, and the start timestamp. The `PROCESS`
record gives the actual exit code, total elapsed time including rendering, and
finish timestamp. The Tk map review tool
in `Tools/PreviewHarness` uses the QA `PreviewHarness.exe` and renders its
state dumps with `preview_render.py`. FA2sp's "Map Generator" tab calls the
same generator through its DLL build.
