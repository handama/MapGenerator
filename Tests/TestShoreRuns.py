import sys
import json
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'Tools'))
from MeasureShoreRuns import directed_summary,runs


class ShoreRunsTest(unittest.TestCase):
    def test_cliff_ramp_keeps_the_same_directed_run(self):
        c=dict(kind="cliff",closed=False,points=[(0,0),(3,0),(5,0),(7,0),(7,6)],
               ramp_spans=[{"first":1,"last":2}])
        d=directed_summary([c])
        self.assertEqual(d["cliff"]["over_six"],1)
        self.assertEqual(d["cliff"]["maximum"],7)
        self.assertEqual(d["cliff"]["over_six_materials"],{"cliff+ramp":1})
        self.assertEqual(d["shore"]["maximum"],0)
    def test_frozen_downstream_real_map(self):
        fixture = Path(__file__).parent / 'Fixtures/ShoreDirectionRuns/0006-downstream.json'
        paths = json.loads(fixture.read_text(encoding='utf-8'))['paths']
        lengths = sorted(r['length'] for p in paths for r in runs(p) if r['length'] > 6)
        self.assertEqual(lengths, [7, 8, 8, 10])

    def test_mixed_segment_widths_and_reverse(self):
        found = runs(dict(points=[(0, 0), (2, 0), (3, 0), (7, 0), (7, 2), (6, 2)], closed=False))
        self.assertEqual([r['length'] for r in found], [7, 2, 1])

    def test_ring_seam_combines_only_same_direction(self):
        path = dict(points=[(2, 0), (5, 0), (5, 3), (0, 3), (0, 0)], closed=True)
        found = runs(path)
        self.assertEqual(found[0]['length'], 5)
        self.assertEqual(found[0]['start'], (0, 0))
        self.assertEqual(len(found), 4)


if __name__ == '__main__':
    unittest.main()
