# MapGenerator

The terrain generator behind FA2sp's "Map Generator" tab.

`Release\` ships exactly two executables:

| File | What it is |
| --- | --- |
| `MapGeneratorCli.exe` | the generator: one map per run, `.yrm`/`.map` out, line protocol (see [docs/CliProtocol.md](docs/CliProtocol.md)) |
| `MapGeneratorGUI.exe` | the window (地图生成器). Windows Forms, .NET Framework 4.8 (Windows 7 SP1 and newer). It starts `MapGeneratorCli.exe` once per map and shows the radar frame the tool wrote. |

Nothing else belongs in `Release\`. The folders under it are development
output: `PreviewHarness\`, `Tests\`, `TerrainQuality\`, `MapReview\`, the `*QA`
folders and `Maps\` (the window's default output).

## The window

`MapGeneratorGUI.exe` is plain Windows Forms: system colours, system font, no
custom theme.

- It generates nothing itself. 生成 starts `MapGeneratorCli.exe` once per map
  and reads the line protocol; the preview is the radar frame the tool wrote
  (`--radar`).
- The layout is built from `TableLayoutPanel`s and one DPI factor
  (`Graphics.DpiX / 96`): 100% and 150% scaling look the same, and nothing is
  placed by absolute pixel coordinates. Labels never clip, because every row is
  sized by its content.
- Each run gets its own folder; `generate.log` beside the map holds the tool's
  records without the `PROGRESS` lines.

Two headless modes are useful when checking a build:

```bat
MapGeneratorGUI.exe --selftest <dir>   :: generate one map, write selftest.json
MapGeneratorGUI.exe --ui-report <file> :: write DPI, sizes and whether the settings column fits
```

## Build

```bat
msbuild MapGenerator.sln /p:Configuration=Release /p:Platform=x86
```

| Project | Output |
| --- | --- |
| `MapGenerator\MapGeneratorCli.vcxproj` | `Release\MapGeneratorCli.exe` |
| `Gui\MapGeneratorGUI.csproj` | `Release\MapGeneratorGUI.exe` (needs the .NET Framework 4.8 targeting pack) |
| `MapGenerator\PreviewHarness.vcxproj` | `Release\PreviewHarness\PreviewHarness.exe` (test tool) |

The two native projects compile the same `MapGen*.cpp` sources; intermediate
files stay in their own folders (`Release-cli\`, `harness-Release\`).

A distribution of the command-line tool is `MapGeneratorCli.exe` plus:

- `rmgmd.ini`, `rulesmd.ini`, `artmd.ini`, `temperatmd.ini`, `snowmd.ini`
  (see `相关INI\`) next to it, and
- `Tile资源\` two levels above it (`<exe>\..\..\Tile资源\`).

`MapGeneratorGUI.exe` looks for `MapGeneratorCli.exe` next to itself. When it
runs from this repository it finds `相关INI` and the tile art through
`Release\MapGenerator-master\Tile资源`; a shipped copy expects `相关INI` beside
the executables and `Tile资源` two levels up, exactly like the command-line
tool.

## Configurations

| Configuration | Diagnostics (`rmg_diag.log`, `*.state`, profiling) | Used by |
| --- | --- | --- |
| `Release` | compiled out | the shipped tools |
| `QA` | compiled in, `RMG_DIAG=1` etc. still work | `preview.ps1`, `Tests\RunTerrainTests.ps1`, `Tools\*.ps1` |
| `Debug` | compiled in | local debugging |

Shipping builds cannot write a diagnostic file even with the environment
switches set — the call sites are gone, not just disabled. The single switch is
`MapGenerator/MapGenDiag.h`.

## Development tools (not part of the release)

- `Release\PreviewHarness\PreviewHarness.exe` — the batch/stage driver behind
  `preview.ps1`: generates with diagnostics on and writes the `.state` dumps
  `preview_render.py` reads.
- `Release\Tests\TerrainTests.exe` — the terrain regression suite, built by
  `Tests\RunTerrainTests.ps1`.
- `Tools\PreviewHarness\preview.ps1` — command-line generate + render, for
  exploring terrain without the window.
- `Tools\PreviewHarness\map_review.py` — the Tk review tool the WinForms window
  replaced; kept because `preview_render.py` and the review workflow use it.
- `Scripts\..\..\Scripts\RunUnitTest.bat` — the host (FA2sp) unit tests, from
  the repository root.

## Tests

```bat
Tests\RunTerrainTests.ps1              :: builds the QA configuration and runs the terrain tests
Scripts\..\..\Scripts\RunUnitTest.bat  :: host unit tests, from the repository root
```

The QA scripts in `Tools\` compile the same `QA` objects; they still honour
`RMG_DIAG`, `RMG_CAPTURE_*` and `RMG_PROFILE_*`.
