"""Check exported cliff traces against temperate TMPs, without generating a new map."""
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "MapGenerator/Tools"))
from AnalyzeTerrainMetrics import build_tilesets, read_ini, section_base
from ContourFits import review


class RampContoursTest(unittest.TestCase):
    # Local (0,0) is in the middle of the map. An elevated bottom catches
    # accidental comparisons with absolute map level 2.
    origin = 60
    datum = 4
    tiles = ROOT / "Release/MapGenerator-master/Tile资源/温和"
    override = ROOT / "Release/Resources/HighPriority"
    ini = next(p for p in (ROOT / "MapGenerator").iterdir() if (p / "temperatmd.ini").exists())

    @classmethod
    def setUpClass(cls):
        cfg = read_ini(cls.ini / "temperatmd.ini")
        sets = build_tilesets(cfg)
        cls.bases = {name: section_base(cfg, sets, key)[0] for name, key in
                     (("ramp", "CliffRamps"), ("slope", "RampBase"), ("cliff", "CliffSet"))}

    def setUp(self):
        self.cells = {}

    def stamp(self, name, slot, x, y, datum=None):
        datum = self.datum if datum is None else datum
        file = f"{name}{slot:02d}.tem"
        path = self.override / file
        data = (path if name == "ramp" and path.exists() else self.tiles / file).read_bytes()
        w, h = struct.unpack_from("<II", data)
        for sub, offset in enumerate(struct.unpack_from(f"<{w*h}I", data, 16)):
            if offset:
                at = (x + sub % w, y + sub // w)
                self.assertNotIn(at, self.cells)
                self.cells[at] = (self.bases[name]+slot-1, sub, datum+data[offset+40])

    def paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            state, paths = tmp / "test.state", tmp / "paths.json"
            state.write_text("60 60 4\n" + "".join(
                f"{self.origin+x} {self.origin+y} {tile} {sub} {z}\n"
                for (x, y), (tile, sub, z) in self.cells.items()), encoding="ascii")
            run = subprocess.run([ROOT / "MapGenerator/Release/Tests/TerrainConnectionCheck.exe",
                                  "--contour-paths", paths, self.ini, self.tiles, self.override, "0",
                                  state, tmp / "audit.json"], capture_output=True)
            # The deliberately open ends of these cutouts have hard audit
            # findings. An invocation or asset loading failure returns 2.
            self.assertIn(run.returncode, (0, 1), run.stderr)
            return json.loads(paths.read_text())

    def test_all_straight_flanks_touching_and_separated(self):
        for slope in range(1, 5):
            for width in (0, 3):
                with self.subTest(slope=slope, width=width):
                    self.cells.clear()
                    far = 3 + width
                    placements = {1: [(8,0,0),(9,0,far),(10,2,far+1)],
                                  2: [(5,0,0),(6,far,0),(7,far+1,2)],
                                  3: [(4,0,0),(3,0,far)], 4: [(1,0,0),(2,far,0)]}
                    for placement in placements[slope]:
                        self.stamp("ramp", *placement)
                    fixed = 2 if slope <= 2 else 1
                    def at(lane):
                        return (fixed, lane) if slope % 2 else (lane, fixed)
                    for lane in range(3, far):
                        self.stamp("slope", slope, *at(lane), self.datum+2)
                    # Two four-cell stubs are individually too short to score.
                    wall = {1: 38, 2: 26, 3: 18, 4: 8}[slope]
                    for lane in [*range(-4,0), *range(far+3,far+7)]:
                        self.stamp("cliff", wall, *at(lane))
                    path, = self.paths()
                    ramp, = path["ramp_spans"]
                    self.assertEqual(ramp["middle_cells"], width)
                    self.assertEqual(path["datum"], self.datum)
                    self.assertEqual((ramp["first"], len(path["points"])-1-ramp["last"]), (4,4))
                    centers = [tuple(v-self.origin for v in p) for p in
                               path["points"][ramp["first"]+1:ramp["last"]]]
                    expected = [at(i) for i in range(2, far+1)]
                    self.assertIn(centers, (expected, expected[::-1]))
                    self.assertTrue(any(h["model"] == "line" and h["score"] > 99 and h["ramp_ids"] == [0]
                                        for h in review([path])["matches"]))

    def test_corner_treads_preserve_the_actual_elbow(self):
        # Each example has the same 5x4 opening, but different native flanks,
        # slope directions and +2 elbow. The chord would miss that elbow.
        for diagonal, flanks, pivot, horizontal, vertical in (
                (8, [(8,-3,-4),(2,3,0)], (-1,1),  4, 1),
                (5, [(6,3,-3),(7,4,-1),(9,-3,2),(10,-1,3)], (-1,-1), 2, 1),
                (6, [(3,0,2),(5,-5,-3)], (1,-1), 2, 3)):
            with self.subTest(diagonal=diagonal):
                self.cells.clear()
                for placement in flanks:
                    self.stamp("ramp", *placement)
                x,y = pivot
                hx,vy = (-1 if diagonal == 6 else 1), (-1 if diagonal == 8 else 1)
                expected = [(x+i*hx,y) for i in (4,3,2,1)] + [pivot] + [(x,y+i*vy) for i in (1,2,3)]
                for i, at in enumerate(expected[1:-1], 1):
                    slope = horizontal if i < 4 else diagonal if i == 4 else vertical
                    self.stamp("slope", slope, *at, self.datum+2)
                if diagonal == 8:
                    for distance in range(10):
                        self.stamp("cliff", 8, 6+distance, 1)
                        self.stamp("cliff", 38, -1, -5-distance)
                path, = self.paths()
                ramp, = path["ramp_spans"]
                self.assertEqual(ramp["middle_cells"], 6)
                centers = [tuple(v-self.origin for v in p) for p in
                           path["points"][ramp["first"]+1:ramp["last"]]]
                self.assertIn(centers, (expected, expected[::-1]))
                if diagonal == 8:
                    self.assertTrue(any(h["model"] == "corner" and h["right_angle_score"] > 90
                                        and h["ramp_ids"] == [0] for h in review([path])["matches"]))

    def test_two_level_treads_link_diagonally_adjacent_centers(self):
        # The ramp at (83,151) on 0003 has a lateral shift of one cell.
        # Reproduce its center strip on an elevated datum. The two level+1
        # tiles are physically necessary but must never appear as +2 centers.
        self.stamp("ramp", 8, -2, -2)
        self.stamp("ramp", 9, -2, 4)
        self.stamp("ramp", 10, 0, 5)
        for slope,x,y,z in [(13,0,1,2),(13,-1,1,1),(1,-1,2,2),(16,-1,3,1),(16,0,3,2)]:
            self.stamp("slope", slope, x, y, self.datum+z)
        path, = self.paths()
        ramp, = path["ramp_spans"]
        self.assertEqual(ramp["middle_cells"], 3)
        expected = [(0,0),(0,1),(-1,2),(0,3),(0,4)]
        centers = [tuple(v-self.origin for v in p) for p in path["points"][1:-1]]
        self.assertIn(centers, (expected, expected[::-1]))
        del self.cells[-1,1]
        self.assertFalse(any(path["ramp_spans"] for path in self.paths()))

    def test_interrupted_midline_cannot_join_flanks(self):
        for defect in ("height", "flat", "reversed", "saddle", "split", "datum"):
            with self.subTest(defect=defect):
                self.cells.clear()
                self.stamp("ramp", 5, 0, 0)
                datum = self.datum + (defect == "datum")
                if defect != "split":
                    self.stamp("ramp", 6, 5, 0, datum)
                self.stamp("ramp", 7, 6, 2, datum)
                self.stamp("slope", 2, 3, 2, self.datum+2)
                if defect == "flat":
                    self.cells[4,2] = (0,0,self.datum+2)
                else:
                    slope = {"reversed": 4, "saddle": 17}.get(defect, 2)
                    self.stamp("slope", slope, 4, 2, self.datum+2+(defect == "height"))
                self.assertFalse(any(path["ramp_spans"] for path in self.paths()))


if __name__ == "__main__":
    unittest.main()
