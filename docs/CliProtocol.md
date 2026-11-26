# MapGeneratorCli — command-line interface

`MapGeneratorCli.exe` generates **one** map per run and writes **one** map file.
It is the only build that contains the generator, so it is also what the GUI
runs; batching is the caller's job (call it once per map).

Nothing else is written: no `rmg_diag.log`, no `*.state` frames, no profiling
output — a release build has none of that code. A run leaves the map file
behind and nothing else.

## Contents

- [Command line](#command-line)
- [Line protocol](#line-protocol)
- [Exit codes](#exit-codes)
- [Examples](#examples)
- [Where the data comes from](#where-the-data-comes-from)
- [How the GUI uses it](#how-the-gui-uses-it)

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
| `--time <name>` | `morning`, `afternoon`, `dusk`, `night` | `afternoon` |
| `--size <name>` | `small`, `medium`, `large`, `huge` | `medium` |
| `--width <n>`, `--height <n>` | explicit extent in the generator's own form (visible size + 4 / + 12), overriding `--size` | derived from `--size` |
| `--players <n>` | `0` … `8` | `2` |
| `--ore <name\|n>` | `low`, `medium`, `high`, `max`, or the slider's percent `0` … `100` | `medium` |
| `--water`, `--cliffs`, `--connectivity`, `--veg`, `--slopes`, `--roads`, `--highways <0…100>` | editor sliders; omitted = the value the seed rolled | rolled |
| `--tech <0\|1>` | tech buildings on or off | rolled |
| `--start-area <n>` | starting area in cells, raised to the 36-cell minimum when `--players` is not 0 | `400` |
| `--highway <n>` | shorthand for `--highways` | `50` |
| `--user-seed <n>` | one editor-style seed: derives both seeds below | |
| `--seed <n>` | 32-bit global seed; `0` means "one per run" | `0` |
| `--map-seed <n>` | 32-bit terrain seed; `0` is the retail constant | `0` |
| `--state <file>` | also write the renderer's `.state` dump | off |
| `--json <file>` | also write the report (audit issues, stats) | off |
| `--game-ini <dir>` | folder with `rulesmd.ini` / `temperatmd.ini` etc. | next to the executable |
| `--tile-art <dir>` | folder holding the `温和\` / `雪地\` theater art | `<exe>\..\..\Tile资源` |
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
| `STATE <path>` | only with `--state`, after the dump was written |
| `REPORT <path>` | only with `--json`, after the report was written |
| `STATS k=v [k=v ...]` | terrain counters and error totals |
| `WARN <text>` | non-fatal problem |
| `ERROR <text>` | a problem that stops the run |
| `RESULT ok ...` / `RESULT failed ...` | always the last line |

`STATS` keys:

| Key | Meaning |
| --- | --- |
| `cells` | map cells |
| `water`, `shore`, `cliff`, `ramp`, `watercliff`, `bare`, `high` | per-feature cell counts |
| `hard` | hard audit errors (must be `0` for a `RESULT ok`) |
| `fallback`, `seam`, `cliff-partial` | repair counters |

A successful `RESULT` carries `attempt`, `terrain` (`dry`, `inland-water`,
`ocean`), `water`, `width`, `height`. A failed one carries `stage`, `hard` and a
trailing `reason=<free text to end of line>`; `reason` is always last because it
may contain spaces or parentheses.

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
rem One skirmish map into the current directory, default settings.
MapGeneratorCli

rem Reproducible archipelago map for four players.
MapGeneratorCli --out D:\maps --type multi --land archipelago --players 4 ^
                --highway 40 --seed 271061750
```

```bat
rem Reproducible map, radar frame for a launcher, progress records for a bar.
MapGeneratorCli --out D:\maps --name demo --seed 271061750 --map-seed 42 ^
                --land archipelago --players 4 --progress --radar D:\maps\demo.png
```

```text
MAPGEN 1
PARAM land=archipelago theater=temperate time=afternoon players=4 size=medium ore=medium type=multi start-area=400 highway=50
PARAM seed=271061750 map-seed=42
PROGRESS 55
...
RADAR D:\maps\demo.png
OUT D:\maps\demo.yrm
STATS cells=13005 water=6738 shore=2808 cliff=94 ramp=0 watercliff=56 bare=1200 high=165 hard=0 fallback=0 seam=17 cliff-partial=0
RESULT ok attempt=0 terrain=ocean water=23 width=77 height=85
```

A shell that only wants the file:

```bat
for /f "tokens=1,*" %%a in ('MapGeneratorCli --out D:\maps') do if "%%a"=="OUT" set MAP=%%b
```

## Where the data comes from

The tool reads the game data itself, in this order:

1. `RMGMD.INI` next to the executable (falls back to built-in defaults).
2. `rulesmd.ini`, `artmd.ini`, `temperatmd.ini`, `snowmd.ini` next to the
   executable, then in the parent directory, then in `<exe>\..\..\相关INI\`.
3. Tile frames from `<exe>\..\..\Tile资源\<温带|雪地>\`.

So a distribution is: `MapGeneratorCli.exe` plus those INIs and the `Tile资源`
folder in the layout above. `--game-ini` and `--tile-art` replace the search
with an explicit folder, which is what the window does when it runs the tool
from the repository instead of a shipped layout. The editor build
(`FA2sp.dll`) does not use any of this — it is fed by the editor's own parsed
INIs.

## The .state dump and the report

`--state out/map.state` writes the renderer's cell dump: one header line
(`map width`, `map height`, `base level`), then one line per cell:
`x y tile sub level ramp locked mark overlay overlayData`. Nothing else is in
the file, and nothing writes it unless asked — a release build of the tool has
no hidden frame capture.

`--json out/map.json` writes the machine-readable result: the derived seeds, the
parameters, the map metrics, the terrain counters and the generator's own audit
(`audit.issues`, each with `code`, `hard` and coordinates). This is where a front
end finds out *why* a map needs review without parsing `STATS`.

When generation is rejected, the same paths gain a `-rejected` copy:
`map-rejected.state`, `map-rejected.audit.json` and `map-rejected.yrm`. Those are
the only files written on failure, and only when `--state` / `--json` were asked
for.

## How a front end uses it

Everything a launcher needs is in the records above: `PROGRESS` for a bar,
`PARAM` to show the settings actually used, `OUT` for the file, `STATS` for the
error counters, `RESULT` and `WARN`/`ERROR` for the outcome. Run it once per map;
the caller owns any batching (seeds, parallelism, retries).

The window shipped with this generator (`Tools/PreviewHarness`, started by
`RunMapGenerator.bat`) runs exactly this executable: it adds `--state`, `--json`,
`--game-ini` and `--tile-art`, then renders the dump with
`preview_render.py`. FA2sp's own "Map Generator" tab talks to the same generator
through its DLL build. Nothing in the protocol is private to either of them.
