import sys
import unittest
from collections import Counter, defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools"))
from CorpusShoreRhythm import normalize, observe, shore_blocks


def sample(slots):
    # Traversal starts east along a south-facing bank. A corner turns the
    # direction and the following synthetic piece uses the same new wet side.
    d, x, y = 1, 0, 0
    points, pieces = [(x, y)], []
    dirs = ((0,-1),(1,0),(0,1),(-1,0))
    for i, command in enumerate(slots):
        outgoing = (d + {"R":1, "L":-1}.get(command, 0)) % 4
        def port(facing, wet):
            return [facing, 1 if wet == (2 if facing % 2 else 1) else 2, 0, "shore"]
        entry = port(d ^ 2, (d + 1) % 4)
        leave = port(outgoing, (outgoing + 1) % 4)
        fx, fy = dirs[d]
        wx, wy = dirs[(d + 1) % 4]
        n = 2 if command == "D" else 1
        shift = {"O":1, "I":-1}.get(command, 0)
        if command in "RL":
            fx, fy = (fx + dirs[outgoing][0])/2, (fy + dirs[outgoing][1])/2
        pieces.append(dict(slot=i+1, tile=100+i, kind="shore", x=x, y=y,
                           first=i, last=i+1, enter=entry, exit=leave))
        x, y = x+n*fx+shift*wx, y+n*fy+shift*wy
        points.append((x,y))
        d = outgoing
    return points, pieces


class CorpusShoreRhythmTest(unittest.TestCase):
    def stats(self, sequence):
        points, pieces = sample(sequence)
        stat = defaultdict(Counter)
        observe(normalize(pieces, points), False, stat, {})
        return stat

    def test_water_side_and_reverse_are_equivalent(self):
        points, pieces = sample("OSRLIS")
        reverse = [dict(p, first=p['last'], last=p['first'], enter=p['exit'], exit=p['enter'])
                   for p in reversed(pieces)]
        self.assertEqual(normalize(pieces, points), normalize(reverse, points))
        self.assertEqual([p.category for p in normalize(pieces, points)],
                         ["waterward","straight","turn_water","turn_land","landward","straight"])

    def test_choices_at_real_joints_and_open_end_censoring(self):
        stats = self.stats("DDODDSRSLI")
        self.assertEqual(stats['decide_2'], {'straight':1})
        self.assertEqual(stats['decide_4'], {'straight':1})
        self.assertEqual(stats['decide_5'], {'two_corner_offset':1})
        self.assertEqual(stats['decide_1'], {'corner':1})
        self.assertFalse(stats['decide_3'])
        self.assertEqual(self.stats("ODSRS")['decide_3'], {'corner_unresolved':1})

    def test_special_material_breaks_a_ring_only_at_the_material(self):
        points, pieces = sample("SSOS")
        pieces[1]['kind'] = 'water_bridge'
        groups = list(shore_blocks(dict(closed=True, points=points, pieces=pieces)))
        self.assertEqual(len(groups), 1)
        self.assertFalse(groups[0][1])
        self.assertEqual([p.slot for p in groups[0][0]], [3,4,1])

    def test_long_offsets_cannot_enter_short_offset_statistics(self):
        points,pieces = sample("OSSO")
        for slot in (41,42):
            pieces[1]['slot'] = slot
            groups = list(shore_blocks(dict(closed=False, points=points, pieces=pieces)))
            self.assertEqual([[p.slot for p in section] for section,_ in groups],[[1],[3,4]])


if __name__ == "__main__":
    unittest.main()
