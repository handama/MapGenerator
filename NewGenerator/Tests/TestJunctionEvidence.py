"""Small positive and corrupted replays of the frozen junction evidence."""

from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from VerifyJunctions import replaced_interval, verify_capture, verify_clipped_shore, verify_edge_split, verify_reaches


class ClippedShore(unittest.TestCase):
    """001110-0035. The diagonal map boundary clips wet subcell 2 of a 3x2 shore."""

    def setUp(self):
        self.frames = {i: (0, material, 0) for i, material in enumerate((14, 10, 10, 14, 14, 10))}
        self.paved = {(328+i%3, 130+i//3): (102, i, 0, 0) for i in self.frames if i != 2}
        self.native = self.paved.copy()
        self.owners = {at: dict(structure='shore', contour=35, tile=102, subTile=frame[1])
                       for at, frame in self.paved.items()}
        self.actual = {35: (False, 0, [(328, 130, 1), (329, 131, 0), (329, 131, 1)])}
        self.body = {(330, 131), (330, 132)}
        self.wet = dict.fromkeys(self.body | {(329, 130)}, 5)

    def check(self, bounds=(200, (3, 5, 194, 189))):
        verify_clipped_shore((329, 130), 5, 0, bounds, 200, lambda tile: (3, self.frames),
                             self.actual, self.owners, self.native, self.paved, self.wet, self.body)

    def test_exact_native_continuation(self):
        self.check()
        self.frames[2] = (0, 14, 0)
        with self.assertRaisesRegex(RuntimeError, 'no native wet continuation'):
            self.check()

    def test_complete_visible_footprint(self):
        for layer in (self.paved, self.native, self.owners):
            with self.subTest(layer=layer):
                part = layer.pop((328, 131))
                with self.assertRaisesRegex(RuntimeError, 'incomplete'):
                    self.check()
                layer[328, 131] = part

    def test_playable_or_unrelated_water(self):
        with self.assertRaisesRegex(RuntimeError, 'detached water'):
            self.check((200, (0, 0, 200, 200)))
        self.wet[330, 131] = 6
        with self.assertRaisesRegex(RuntimeError, 'incomplete'):
            self.check()

    def test_wrong_directed_wet_face(self):
        self.actual[35][2][0] = (329, 130, 3)
        with self.assertRaisesRegex(RuntimeError, 'wet terminal'):
            self.check()

    def test_missing_interior_face(self):
        del self.actual[35][2][1]
        with self.assertRaisesRegex(RuntimeError, 'native shore faces'):
            self.check()

    def test_clipped_cliff_requires_a_complete_low_side_cap(self):
        # 001110-0026. Both in-map raised frames cover the directed low side.
        frames = dict.fromkeys(range(3), (4, 15, 0))
        cells = {(135, 66): (75, 1, 4, 0), (134, 67): (75, 2, 4, 0)}
        owners = {p: dict(structure='water-cliff', contour=64, tile=75, subTile=c[1]) for p, c in cells.items()}
        actual = {64: (False, 0, [(135, 67, 3), (135, 67, 0), (136, 66, 3)])}

        def trace():
            return verify_clipped_shore((135, 66), 2, 0, (200, (3, 5, 194, 189)), 200, lambda t: (2, frames),
                                        actual, owners, cells, cells, dict.fromkeys(cells, 2), {(134, 67)})

        self.assertEqual(trace(), {(135, 66)})
        frames[0] = (0, 15, 0)
        with self.assertRaisesRegex(RuntimeError, 'unsupported clipped cliff'):
            trace()

    def test_every_clipped_corner_needs_the_same_template(self):
        # 165415-0018. Two consecutive clipped turns are separated by
        # three visible wet frames, one from a complete in-map piece.
        pieces = {109: (22, 178, [10, 10, 10, 14, 14, 14]),
                  125: (24, 178, [10, 14, 14, 14]), 111: (24, 176, [10, 10, 10, 14])}
        cells, owners, wet = {}, {}, {}
        for tile, (x, y, materials) in pieces.items():
            for sub, terrain in enumerate(materials):
                p = x + sub % 2, y + sub // 2
                if sum(p) <= 200:
                    continue
                cells[p] = tile, sub, 0, 0
                owners[p] = dict(structure='shore', contour=22, tile=tile, subTile=sub)
                if terrain == 10:
                    wet[p] = 1
        actual = {22: (False, 0, [(22, 180, 0), (23, 179, 3), (23, 179, 0), (24, 179, 0),
                                  (25, 178, 3), (25, 177, 3), (25, 177, 0)])}

        def read(tile):
            return 2, {i: (0, terrain, 0) for i, terrain in enumerate(pieces[tile][2])}

        def trace():
            return verify_clipped_shore((22, 179), 1, 0, (200, (3, 5, 194, 189)), 200, read,
                                        actual, owners, cells, cells, wet, {(25, 176)})

        self.assertEqual(trace(), {(22, 179), (23, 178), (24, 177), (24, 178)})
        pieces[111][2][0] = 14
        with self.assertRaisesRegex(RuntimeError, 'no native wet continuation'):
            trace()

    def test_disconnected_water_bodies(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'map.yrm').write_text('[Map]\nSize=0,0,200,200\nLocalSize=3,5,194,189\n')
            (root / 'water-regions.tsv').write_text('region\tlevel\n5\t0\n')
            (root / 'paved-water.tsv').write_text('x\ty\tregion\tlevel\n' + ''.join(
                f'{x}\t130\t5\t0\n' for x in (312, 313, 322, 323)))
            with self.assertRaisesRegex(RuntimeError, 'disconnected water reach'):
                verify_reaches(root, {5: (5, 0)}, None, {}, {}, {})


class MovedBank(unittest.TestCase):
    """151749-0038. The two old wet arms of junction 23 met at (361, 226)."""

    def setUp(self):
        self.parent = [(364, y, 3) for y in range(236, 232, -1)] + [
            (363, 232, 2), (363, 232, 3), (362, 231, 2), (362, 231, 3), (361, 230, 2)
        ] + [(361, y, 3) for y in range(230, 225, -1)]
        other = [(360, 225, 2)] + [(360, y, 3) for y in range(225, 220, -1)] + [(360, 221, 0)]
        self.sources = [{}, {10: (False, 0, self.parent), 11: (False, 0, other)}]
        wall = [(x, 231, 2) for x in range(365, 359, -1)] + [(360, y, 3) for y in range(231, 220, -1)]
        self.shores = {0: (False, 0, [(368, 231, 2)]), 1: (False, 0, wall)}
        self.ports = [dict(junction=23, x=366, y=231, facing=3, family=2, start=1, level=0, contour=1, width=2),
                      dict(junction=23, x=367, y=231, facing=1, family=1, start=0, level=0, contour=0, width=2)]
        self.arcs = [dict(junction=23, socket=0, contour=1, bank=1, guide=11, station=1,
                          length=7, first=0, past=1, approach=3),
                     dict(junction=23, socket=1, contour=0, bank=1, guide=10, station=13,
                          length=14, first=7, past=14, approach=3)]

    def check(self):
        verify_capture('frozen', self.ports, self.arcs, self.sources, {}, self.shores, self.shores)

    def test_translation_needs_prior_arms(self):
        self.check()
        with self.assertRaisesRegex(RuntimeError, 'unproven terminal translation'):
            verify_capture('frozen', self.ports[1:], [self.arcs[1] | {'socket': 0}], self.sources, {}, self.shores)

    def test_interval_stops_at_any_surviving_edge(self):
        self.arcs[1]['first'] = 6
        with self.assertRaisesRegex(RuntimeError, 'replacement interval'):
            self.check()

    def test_wrong_original_end(self):
        self.arcs[1]['station'] -= 1
        with self.assertRaisesRegex(RuntimeError, 'unproven terminal translation'):
            self.check()

    def test_unrelated_original_parent(self):
        self.parent[-1] = (361, 226, 2)
        with self.assertRaisesRegex(RuntimeError, 'unrelated original banks'):
            self.check()

    def test_closest_surviving_station(self):
        self.arcs[0]['station'] += 1
        with self.assertRaisesRegex(RuntimeError, 'wrong original directed terminal'):
            self.check()

    def test_closed_source_wraps_at_station_zero(self):
        parent = True, 0, [(8, 8, k) for k in range(4)]
        self.assertEqual(replaced_interval(parent, 1, True, {(8, 8, 1), (8, 8, 2)}, False), (3, 5))


class EdgeSplit(unittest.TestCase):
    def test_only_a_recorded_perimeter_edit_can_split_the_arm(self):
        # 161903-0030. Only the middle four directed edges were replaced.
        line = [(330, 132, 3), (330, 131, 3), (329, 130, 2),
                (329, 130, 3), (328, 129, 2), (327, 129, 2)]
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ('after-clearance', 'confirmed-contours'):
                (root / f'{name}.txt').write_text(
                    'contour 0 0 0 2\n330 132 3\n330 132 0\ncontour 1 0 0 2\n327 129 1\n327 129 2\n')
            (root / 'confirmed-shore-guides.txt').write_text('')
            (root / 'confirmed-curve-ends.tsv').write_text(
                'family\tcurve\tend\tstatus\nboundary\t0\t1\tedge\nboundary\t1\t0\tedge\n')
            (root / 'cliffs.state').write_text('200 200 0\n')
            edits = root / 'clearance-edits.tsv'
            rows = 'result\tx\ty\nmove\t330\t131\nmove\t329\t130\n'
            edits.write_text(rows + 'move\t328\t129\n')
            verify_edge_split(root, (False, 0, line), {1: 0, 0: 1})
            edits.write_text(rows)
            with self.assertRaisesRegex(RuntimeError, 'perimeter edits'):
                verify_edge_split(root, (False, 0, line), {1: 0, 0: 1})


if __name__ == '__main__':
    unittest.main()
