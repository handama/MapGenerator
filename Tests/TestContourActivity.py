"""Local activity must describe both steady curvature and intermittent changes."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"Tools"))
from ContourActivity import activity,canonical_curve,episodes,excursions,weighted_percentiles


class ContourActivityTest(unittest.TestCase):
    def test_straight_and_steady_arc_cannot_be_a_departure_and_return(self):
        straight=canonical_curve([(0,0),(100,0)],False)
        self.assertFalse(any(activity(straight,10)[0]))
        angle=np.linspace(-2.5,2.5,600)
        arc=canonical_curve(list(zip(30*np.sin(angle),30*np.cos(angle))),False)
        v,rev,_=activity(arc,10)
        self.assertAlmostEqual(np.median(v),np.degrees(10/30),delta=.2)
        self.assertEqual(np.median(rev),0.)
        self.assertEqual(excursions(arc,20)["same_curve"],0)
        self.assertEqual(excursions(straight,20)["same_curve"],0)

    def test_deviation_recovers_original_line_or_arc(self):
        x=np.arange(0,85,.25)
        y=np.where((x>30)&(x<44),5*np.sin(np.pi*(x-30)/14)**2,0)
        line=canonical_curve(list(zip(x,y)),False)
        self.assertGreater(excursions(line,20)["line"],0)
        t=np.linspace(-2.5,2.5,600)
        radius=30+np.where(np.abs(t)<.25,5*np.cos(np.pi*t/.5)**2,0)
        arc=canonical_curve(list(zip(radius*np.sin(t),radius*np.cos(t))),False)
        self.assertGreater(excursions(arc,20)["arc"],0)

    def test_ring_phase_reversal_weights_and_censored_ends(self):
        ring=[(0,0),(4,13),(13,18),(24,13),(38,10),(34,-17),(18,-11)]
        expected=activity(canonical_curve(ring,True),10)
        for shape in (ring[2:]+ring[:2],list(reversed(ring))):
            self.assertEqual(activity(canonical_curve(shape,True),10),expected)
        high=np.array([1,1,0,1,0,0,1],dtype=bool)
        self.assertEqual(episodes(~high,high,True),(1,7,3))
        self.assertEqual(episodes(~high,high,False),(1,5,0))
        self.assertIsNone(activity(canonical_curve([(0,0),(49,0)],False),10))
        self.assertEqual(weighted_percentiles([10,40],[1,3],[.5]),[40])


if __name__=="__main__":
    unittest.main()
