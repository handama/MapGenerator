# MapGenerator

The terrain generator behind FA2sp's "Map Generator" tab.

维护入口见[地形生成流程维护说明](docs/地形生成流程维护说明.md)，其中包含地形、瀑布、公路、重试及固定种子的验证方法。

`Release\` contains the two executables and can also hold the voxel renderer DLL.

| File | What it is |
| --- | --- |
| `MapGeneratorCli.exe` | the generator: one map per run, `.yrm`/`.map` out, line protocol (see [docs/CliProtocol.md](docs/CliProtocol.md)) |
| `MapGeneratorGUI.exe` | the window (地图生成器). Windows Forms, .NET Framework 4.8 (Windows 7 SP1 and newer). It starts the CLI once per map and shows the rendered image. |
| `CncVxlRenderText.dll` | voxel renderer loaded from the CLI directory |

## The window

`MapGeneratorGUI.exe` is plain Windows Forms: system colours, system font, no
custom theme.

- Select the FA2sp editor directory and the game directory. Choose LocalSize or
  full size, and turn on ore emphasis, player markers or framework mode.
- Terrain wave sits below Wetness. Its 0–100 value and Random checkbox are saved with the other sliders.
- Each batch saves to `Maps\YYYYMMDD-HHMMSS\` by default. Each stem, such as
  `0001-seed-1183377201`, identifies the map, render and generation log.

The window exports JPG by default. To export PNG, set `Format=png` in the
`[Render]` section of `MapGeneratorGUI.ini` beside the executable.

Set `ShowDetailedWarnings=true` in `[Window]` to see generation and preview
warnings. The default is `false`, which reports saved maps as successful.

Two headless modes are useful when checking a build:

```bat
MapGeneratorGUI.exe --selftest <output> <editor> <game>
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
| `MapGenerator\PreviewHarness.vcxproj` | `Release\PreviewHarness\QA\Win32\PreviewHarness.exe` (test tool) |

The two native projects compile the same `MapGen*.cpp` sources; intermediate
files stay in their own folders (`Release-cli\`, `harness-Release\`).

For voxel previews, place `CncVxlRenderText.dll` beside `MapGeneratorCli.exe`.
To copy the DLL during a build, pass its path as `/p:CncVxlRenderDll=...`.
See the [CLI protocol](docs/CliProtocol.md) for directory and render options.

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

- `Release\PreviewHarness\QA\Win32\PreviewHarness.exe` — the batch/stage driver behind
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
