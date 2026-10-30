# Ordinary hills: immutable pre-change inputs

These seven inputs were saved before replacing the old west/north height-field
recurrence. They are restored for both implementations; rerunning a seed after
changing generation is not used as a substitute for this comparison.

| Input | Map | Water | Cliffs | Connectivity | Contents |
| --- | --- | --- | --- | --- | --- |
| `3637062.bin` | 100x150 | 50 | 100 | 56 | Curving shore, waterfalls, cliffs, foundations, player starts |
| `869380406.bin` | 100x150 | 60 | 100 | 56 | Several cliff directions, shore, small cliff decorations |
| `37684046.bin` | 100x150 | 60 | 100 | 56 | Cliff/ramp junctions and multiple ground elevations |
| `32241671.bin` | 100x150 | 60 | 100 | 56 | Dense structural boundaries and ordinary ground between them |
| `flat-4.bin` | 80x80 | 0 | 0 | 56 | Open ground at level 0, ruggedness 20, two tech foundations |
| `flat-5.bin` | 80x80 | 0 | 0 | 56 | Open ground at level 0, ruggedness 60, two tech foundations |
| `flat-6.bin` | 80x80 | 0 | 0 | 56 | Open ground at level 8, ruggedness 100, two tech foundations |

`baseline.tsv` retains the original slope/long-line/parallel-band counts and
the original three-run median times. Current isolated timing results are kept
separately in `Release/OrganicHillsQA/performance.json`.

The local Win32 fixture format starts with magic `0x4F484C31`, work-side length,
base level and the 1024-byte R250 state. It then contains all 80-byte work cells,
a count and all 52-byte map cells, decorative marks, starting points, terrain
object coordinates/names, and structure coordinates/facing/type/house names.
It contains no serialized pointers. It does not change game map formats.

The original start-flat mask predates the new dedicated mask. Its existing
work-byte 69 marks and recorded starting points reconstruct the original
nearest-first 400-cell protection. New generation records that exact flood
directly. The constraint test checks that all 400 cells remain flat.

Run the native frozen-input and constraint checks with:

```powershell
./MapGenerator/Tools/RunTerrainQuality.ps1 -Case organic-hills
./MapGenerator/Tools/RunTerrainQuality.ps1 -Case organic-constraints
python MapGenerator/Tools/ReviewOrganicHills.py
```

The review checks that every saved input row matches its binary fixture,
compares both versions using the same mask from that input, and excludes
immutable cells plus cells sharing their fixed boundary vertices from style
acceptance. It requires at least 40% less long straight contour and parallel
band coverage, with at least 80% of ordinary slope coverage retained.
It also renders paired framework views at the same coordinates, resolving
`fa2extra_temperatmd.ini` and `NewMarbleMadness` through the shared renderer.

The preserved legacy executable and source copies in
`Release/OrganicHillsQA/BeforeSource` / `LegacyHills.exe` are local evidence,
not replacement source files. With no tests/builds running, repeat the isolated
median-of-three timing comparison using:

```powershell
./MapGenerator/Tools/BenchmarkOrganicHills.ps1
```

The benchmark verifies the original fixture, input-dump and reference-output
hashes and enforces the 1.2x hill-stage budget for every sample.

`OrganicHillConstraints` includes positive diagonal/saddle TMP surfaces and
negative controls for detached vertices, mismatched TMP/ramp type, out-of-range
upper corners, sloped foundations and foundations at different heights.
`HeightBudget` also exercises the ordinary hill stage at levels 0, 4, 8 and 12.
