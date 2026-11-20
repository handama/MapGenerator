import importlib.util
import tempfile
import unittest
from pathlib import Path

MODULE = Path(__file__).resolve().parent / "AnalyzeTerrainMetrics.py"
SPEC = importlib.util.spec_from_file_location("AnalyzeTerrainMetrics", MODULE)
metrics = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(metrics)

# With these sections the tile ranges are: 0 clear, 1-2 cliff, 3 water cliff,
# 4 shore, 5 water.
INI = """
[General]
ClearTile = 0
CliffSet = 1
WaterCliffs = 2
ShorePieces = 3
WaterSet = 4

[TileSet0000]
TilesInSet = 1
SetName = Clear

[TileSet0001]
TilesInSet = 2
SetName = Cliff Set

[TileSet0002]
TilesInSet = 1
SetName = Cliff/Water pieces

[TileSet0003]
TilesInSet = 1
SetName = Shore Pieces

[TileSet0004]
TilesInSet = 1
SetName = Water
"""

CLEAR, CLIFF, CLIFF2, WATERCLIFF, SHORE, WATER = 0, 1, 2, 3, 4, 5


def diamond(width, height):
    return [(x, y)
            for y in range(height * 2 + width + 1)
            for x in range(width * 2 + height + 1)
            if width < x + y <= width + 2 * height and abs(x - y) < width]


def write_state(path, cells, width, height, base=2):
    lines = [f"{width} {height} {base}"]
    for (x, y), (tile, sub, level) in cells.items():
        lines.append(f"{x} {y} {tile} {sub} {level} 0 0 0 -1 0")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def patterned(width, height):
    """Same proportions at any size: a fixed rotation over the tile set."""
    pattern = [CLEAR, CLEAR, CLIFF, WATER, CLEAR, SHORE, WATERCLIFF, CLEAR, CLIFF2]
    cells = {}
    for index, at in enumerate(sorted(diamond(width, height))):
        tile = pattern[index % len(pattern)]
        level = 6 if tile in (CLIFF, CLIFF2) else 2
        cells[at] = (tile, 0, level)
    return cells


class FootprintTests(unittest.TestCase):
    def test_sub_is_the_raw_grid_index_not_a_packed_index(self):
        # 3x2 grid, only bits 0,1,4,5 set: raw sub indices are 0,1,4,5.
        source = "static const IsoFootprint kTestFootprints[1] =\n{\n" \
                 "    { 3, 2, 0x33ULL, { 4, 0, 4, 0 } },\n};\n"
        table = metrics.read_footprint_table(source, "kTestFootprints", 1)
        self.assertIsNotNone(table)
        self.assertEqual(sorted(table[0]), [0, 1, 4, 5])
        self.assertEqual(table[0][4], (1, 1, 4))
        self.assertEqual(table[0][5], (2, 1, 0))

    def test_rows_without_a_z_list_are_flat(self):
        source = "static const IsoFootprint kTestFootprints[1] =\n{\n" \
                 "    { 2, 2, 0xFULL },\n};\n"
        table = metrics.read_footprint_table(source, "kTestFootprints", 1)
        self.assertEqual(table[0][3], (1, 1, 0))

    def test_piece_reconstruction_needs_every_frame(self):
        table = [{0: (0, 0, 4), 1: (1, 0, 0)}]
        full = {(5, 5): {"tile": 10, "sub": 0, "level": 6},
                (6, 5): {"tile": 10, "sub": 1, "level": 2}}
        pieces, unmatched, partial, slots, lengths = metrics.reconstruct_pieces(full, 10, table)
        self.assertEqual((len(pieces), unmatched, partial), (1, 0, 0))
        self.assertEqual(dict(slots), {1: 1})
        self.assertEqual(dict(lengths), {2: 1})
        half = {(5, 5): {"tile": 10, "sub": 0, "level": 6}}
        pieces, unmatched, partial, _slots, _lengths = metrics.reconstruct_pieces(half, 10, table)
        self.assertEqual((len(pieces), unmatched, partial), (1, 0, 1))
        wrong_sub = {(5, 5): {"tile": 10, "sub": 2, "level": 6}}
        _pieces, unmatched, _partial, _slots, _lengths = metrics.reconstruct_pieces(
            wrong_sub, 10, table)
        self.assertEqual(unmatched, 1)


class CompareTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.ini = self.root / "stub.ini"
        self.ini.write_text(INI, encoding="utf-8")
        self.river = self.root / "missing.cpp"

    def analyze(self, cells, name, width=4, height=4):
        state = write_state(self.root / f"{name}.state", cells, width, height)
        return metrics.analyze(state, self.ini, self.river)

    def blank(self, width=4, height=4):
        return {at: (CLEAR, 0, 2) for at in diamond(width, height)}

    def test_blank_map_fails_against_a_rich_baseline(self):
        rich = self.analyze(patterned(4, 4), "rich")
        blank = self.analyze(self.blank(), "blank")
        blocked = {item["metric"] for item in metrics.compare(rich, blank)
                   if item["severity"] == "block"}
        self.assertIn("tiles.distinct", blocked)
        self.assertIn("levels.span", blocked)
        self.assertIn("roles.cliff.cells_per_1000", blocked)
        self.assertIn("roles.cliff.types", blocked)
        self.assertIn("roles.watercliff.cells_per_1000", blocked)

    def test_same_map_passes_against_itself(self):
        rich = self.analyze(patterned(4, 4), "rich")
        self.assertEqual([v for v in metrics.compare(rich, rich)
                          if v["severity"] == "block"], [])

    def test_densities_allow_a_larger_map_with_the_same_composition(self):
        small = self.analyze(patterned(4, 4), "small", 4, 4)
        large = self.analyze(patterned(10, 8), "large", 10, 8)
        violations = metrics.compare(small, large)
        blocked = {item["metric"] for item in violations if item["severity"] == "block"}
        self.assertNotIn("roles.cliff.cells_per_1000", blocked)
        self.assertNotIn("tiles.distinct", blocked)
        self.assertIn("map.area", {item["metric"] for item in violations})

    def test_unknown_tile_is_blocked(self):
        cells = self.blank()
        cells[sorted(cells)[0]] = (99, 0, 2)
        report = self.analyze(cells, "unknown")
        self.assertEqual(report["tiles"]["unknown_cells"], 1)
        blocked = {v["metric"] for v in metrics.compare(report, report)
                   if v["severity"] == "block"}
        self.assertIn("tiles.unknown_cells", blocked)


if __name__ == "__main__":
    unittest.main()
