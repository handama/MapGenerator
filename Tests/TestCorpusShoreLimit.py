import sys
import unittest
from collections import Counter
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"Tools"))
from CompareCorpusShoreLimit import long_intervals, measure
from ContourFits import Contour


class HandShoreWindowTests(unittest.TestCase):
    def test_exact_six_and_right_angle_survive(self):
        p=[(0,0),(2,0),(6,0),(6,6),(12,6)]
        self.assertEqual(long_intervals(Contour(p,False)),[])
        counts=Counter()
        measure(p,False,counts)
        self.assertGreater(counts["10/all/windows"],0)
        self.assertEqual(counts["10/all/windows"],counts["10/under_cap/windows"])

    def test_diagonal_full_run_censors_only_overlapping_windows(self):
        p=[(0,0),(3,1.5),(6,3),(6,8),(11,8),(11,13),(16,13),(16,18)]
        bad=long_intervals(Contour(p,False))
        self.assertEqual(len(bad),1)
        self.assertAlmostEqual(bad[0][1],45**.5)
        counts=Counter()
        measure(p,False,counts)
        self.assertLess(counts["10/under_cap/windows"],counts["10/all/windows"])
        self.assertGreater(counts["10/under_cap/windows"],0)

    def test_closed_seam_marks_both_halves(self):
        p=[(3,0),(7,0),(7,3),(3.5,5),(0,3),(0,0),(3,0)]
        c=Contour(p,True)
        bad=long_intervals(c)
        self.assertEqual(len(bad),2)
        self.assertEqual(bad[0],(0,4))
        self.assertEqual(bad[1],(c.port_stations[-1]-3,c.port_stations[-1]))


if __name__=="__main__":
    unittest.main()
