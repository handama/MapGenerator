"""Regression shapes for the offline native contour reviewer, measured in cells."""
import sys
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"Tools"))
from ContourFits import Contour, actionable_matches, arc_fit, broad_windows, compare_stage, line_fit, review
from CompareContourBatches import compare
from CompareNativeContourRisks import paired


def matches(points, closed=False):
    chain = {"points": points, "kind": "cliff", "datum": 0, "closed": closed}
    return review([chain])["matches"]


def corners(points, closed=False):
    return [m for m in matches(points, closed) if m["model"] == "corner"]


class ContourFitsTest(unittest.TestCase):
    def test_short_excursion_returns_to_one_geometric_support(self):
        for circle in (False,True):
            for width,left,right in ((4,15,15),(6,19,23),(8,25,27)):
                s=np.arange(-left,width+right+.1,.5)
                f=np.clip(s/width,0,1)
                bump=2.65*np.sin(np.pi*f)**2*(1+.22*np.sin(2*np.pi*f))
                def trace(d):
                    return ((30-d)*np.sin(s/30)+1j*(30-(30-d)*np.cos(s/30))
                            if circle else s+1j*d)
                for after in ('return','step','turn'):
                    z=trace(bump+(2.3*f if after=='step' else 0))
                    if after=='turn':
                        pivot=z[s==width][0]
                        z[s>width]=pivot+(z[s>width]-pivot)*np.exp(.43j)
                    initial=Contour(list(zip(z.real,z.imag)),False)
                    model='resumed_arc' if circle else 'resumed_line'
                    for curve in (initial,Contour(list(zip(z[::-1].real,z[::-1].imag)),False)):
                        hits=actionable_matches(curve)
                        resumed=[h for h in hits if h['model'].startswith('resumed_')]
                        with self.subTest(circle=circle,width=width,after=after):
                            self.assertEqual([h['model'] for h in resumed],[model] if after=='return' else [])
                            if resumed:self.assertGreaterEqual(min(resumed[0]['arms']),14)
                    if after=='return':
                        self.assertEqual(actionable_matches(initial,include_resumed=False),[])
                        if width==4:
                            r=review([dict(kind='shore',datum=0,closed=False,points=list(zip(z.real,z.imag)))])
                            self.assertEqual(r['resumed_diagnostics'][0]['model'],model)
                            self.assertEqual(r['legacy_actionable_total_severity'],0)
                    # Coarse native ports often wander a fraction of a cell
                    # even along the quiet shoulder. A lasting change of
                    # direction must still be distinguished from this noise.
                    u=np.arange(len(z))*.5
                    jittered=z+1j*(.27*np.sin(.52*u)+.08*np.cos(.91*u))
                    for v in (jittered,jittered[::-1]):
                        hits=actionable_matches(Contour(list(zip(v.real,v.imag)),False))
                        self.assertEqual(any(h['model'].startswith('resumed_') for h in hits),after=='return')

    def test_returning_shoulder_can_cross_native_ring_origin(self):
        pts=[(0,0),(18,0),(20,2),(21,3),(22,1),(24,0),(45,0),
             (50,8),(37,24),(21,29),(10,21),(-4,12)]
        for shift in (0,3,5,9):
            ring=pts[shift:]+pts[:shift]
            hits=actionable_matches(Contour(ring,True))
            found=[h for h in hits if h['model']=='resumed_line' and abs(complex(*h['gap_center'])-(21+2j))<4]
            self.assertTrue(found,shift)

    def test_native_batch_requires_strict_drop_and_both_directions(self):
        def record(n,long_cliff=0):
            return dict(id="one",seed=1,land="inland",cohort="holdout",traced_cells={"cliff":100},
                        short_windows={},ordinary_shore={"events":{},"short_corner_pairs":{},"three_corner_clusters":{}},
                        sites=[dict(terrain="cliff",model="corner",severity=100) for _ in range(n)],
                        directed_runs={kind:dict(maximum=7 if count else 6,over_six=count)
                                       for kind,count in (("shore",0),("cliff",long_cliff))})
        baseline=[record(10)]
        self.assertFalse(paired(baseline,[record(5)])["all_paired"]["contour_acceptance"])
        self.assertTrue(paired(baseline,[record(4)])["all_paired"]["contour_acceptance"])
        self.assertFalse(paired(baseline,[record(4,1)])["all_paired"]["contour_acceptance"])
        self.assertFalse(paired(baseline,[record(4)],60)["all_paired"]["contour_acceptance"])

    def test_short_observations_are_retained_but_do_not_trigger_shape_changes(self):
        theta = np.linspace(0, np.pi/2, 31)
        bend = list(zip(18*np.sin(theta), 18*(1-np.cos(theta))))
        into_bend = [(-12,0)] + list(zip(10*np.sin(theta), 10*(1-np.cos(theta))))
        for points in ([(0,0),(30,0)], bend, into_bend):
            row = review([dict(kind="shore", datum=0, closed=False, points=points)])
            self.assertTrue(row["matches"])
            self.assertEqual(row["actionable"], [])
        for n in (40, 55, 120):
            sites = actionable_matches(Contour([(0,0),(n,0)], False))
            self.assertEqual([(h["model"], h["span"]) for h in sites], [("line", n)])
            self.assertEqual(sites[0]["severity"], 100*n*n)

    def test_sustained_arc_uses_one_lap_of_a_ring(self):
        angle = np.arange(120)*np.pi/60
        ring = list(zip(15*np.sin(angle), 15*np.cos(angle)))
        for vertices in (ring, ring[37:]+ring[:37], list(reversed(ring))):
            curve = Contour(vertices, True)
            sites = actionable_matches(curve)
            self.assertEqual([h["model"] for h in sites], ["arc"])
            self.assertGreater(sites[0]["span"], 90)
            self.assertLessEqual(sites[0]["span"], curve.length)

    def test_native_offset_requires_direction_clearance_and_two_complete_arms(self):
        cue = [(0,0),(19,0),(20,-1),(30,-1)]
        for vertices in (cue, list(reversed(cue))):
            hit, = actionable_matches(Contour(vertices, False))
            self.assertEqual(hit["model"], "offset")
            self.assertAlmostEqual(hit["span"], 30.41)
            self.assertLessEqual(hit["station_span"], hit["span"])
        for bad in ([(0,0),(9,0),(10,1),(25,1)], [(0,0),(12,0),(13,3),(25,3)],
                    [(0,0),(12,0),(17,2),(29,2)], [(0,0),(12,0),(11,1),(23,1)]):
            self.assertNotIn("offset", [h["model"] for h in actionable_matches(Contour(bad, False))])

    def test_hard_turn_requires_two_independently_straight_arms(self):
        for end in ((0,10),(6,11),(10/np.sqrt(2),10/np.sqrt(2))):
            hit, = actionable_matches(Contour([(-10,0),(0,0),end], False))
            self.assertEqual(hit["model"], "corner")
            self.assertGreaterEqual(min(hit["arm_scores"]), 90.)
            self.assertGreaterEqual(hit["score"], 90.)

    def test_translated_motif_across_seam_subdivision_and_direction(self):
        pattern = [(0,0),(6,0),(10,4),(16,4),(20,8),(26,8),(30,12)]
        hit, = actionable_matches(Contour(pattern, False))
        self.assertEqual((hit["model"],hit["periods"],hit["period_legs"]), ("repeat",3,2))
        self.assertFalse(actionable_matches(Contour(pattern[:-1], False)))
        ring = pattern+[(34,18),(2,19),(0,-3)]
        for rotated in (ring, ring[4:]+ring[:4], list(reversed(ring)), [ring[0],(2,0),*ring[1:]]):
            evidence = [e for h in actionable_matches(Contour(rotated, True))
                        for e in (h, *h.get("supporting_evidence",[])) if e["model"]=="repeat"]
            self.assertTrue(any(e["periods"]==3 and abs(e["span"]-34.97)<.01 for e in evidence))

    def test_continuous_strength_precedes_short_axial_site_in_actionable_order(self):
        paths = [dict(kind="cliff", datum=0, closed=False, points=p) for p in
                 ([(-10,0),(0,0),(0,10)], [(0,0),(90,90)])]
        row = review(paths)
        long, short = row["actionable"]
        self.assertIsNone(long["axis_kind"])
        self.assertEqual(short["axis_kind"], "axis_right_angle")
        self.assertGreater(long["severity"], short["severity"])
        self.assertEqual(row["actionable_total_severity"], round(long["severity"]+short["severity"], 2))

    def test_frozen_generated_control_uses_the_original_station_interval(self):
        path = Path(__file__).parent/"Fixtures/ContourContext/holdout-native.json"
        for case in json.loads(path.read_bytes())["chains"]:
            curve = Contour(case["points"], case["closed"])
            start, length = case["interval"]
            def overlap(site):
                return max(0, min(start+length,site["station"]+site.get("station_span", site["span"]))
                           -max(start,site["station"]))
            selected = [site for site in actionable_matches(curve) if overlap(site)>.01]
            if case["classification"]=="corner":
                self.assertEqual([h["model"] for h in selected], ["corner"])
                self.assertGreater(overlap(selected[0])/length, .95)
            else:
                self.assertEqual(selected, [])

    def test_stage_overlap_ignores_subdivision_and_global_height_shift(self):
        def line(y, datum, points):
            return dict(kind="cliff", datum=datum, closed=False, points=[(x,y) for x in points])
        earlier = [line(0,4,[0,5,12]), line(20,4,[0,10])]
        current = [line(0,6,[12,8,0]), line(20,6,[0,20]), line(0,10,[0,12])]
        hits = [dict(chain=i, station=0, span=n) for i,n in enumerate([12,20,12])]
        self.assertEqual(compare_stage(earlier,current,hits,0,2),
                         {"cliff":{"retained":1,"partial":1,"new":1}})
        self.assertEqual([hit["prior_geometry_fraction"] for hit in hits], [1,.5,0])

    def test_whole_bank_envelope_exposes_a_narrow_repeating_meander(self):
        x = np.arange(0, 180.5, .5)
        ripple = 1.4*np.sin(x*2*np.pi/8)
        def envelope(y):
            return broad_windows(Contour(list(zip(x,y)), False), 120)

        starts, peaks, bands = envelope(ripple)
        self.assertTrue(len(starts) > 1 and peaks.max() < 2 and bands.max() < 2)
        self.assertGreater(np.median(envelope(ripple + 10*np.sin(x/16))[1]), 7)
        self.assertIsNone(broad_windows(Contour([(0,0),(42,0)],False),50))

    def test_teeth_do_not_break_a_straight_bank(self):
        path = [(x, (-1)**x*.65) for x in range(31)]
        self.assertTrue(any(m["model"] == "line" and m["score"] > 90 and m["span"] >= 25
                            for m in matches(path)))
        self.assertFalse(corners(path))

    def test_arc_and_curvature_reversal(self):
        arc = [(15*np.cos(t), 15*np.sin(t)) for t in np.linspace(0, np.pi/2, 81)]
        hit = max(matches(arc), key=lambda m: m["span"])
        self.assertEqual(hit["model"], "arc")
        self.assertGreater(hit["arc_score"], 95)
        self.assertAlmostEqual(hit["arc_radius"], 15, delta=.6)
        self.assertFalse(corners(arc))
        stair = [(round(x), round(y)) for x, y in arc]
        digital = max(matches(stair), key=lambda m: m["span"])
        self.assertEqual(digital["model"], "arc")
        self.assertGreater(digital["score"], 90)
        self.assertFalse(corners(stair))
        # The two lobes form an S. Shorter pieces of it may still legitimately
        # score as arcs, so check the score on the entire two-lobe window.
        s = Contour([(x, 3*np.sin(x*np.pi/10)) for x in np.arange(0, 20.1, .25)], False)
        samples = s.at(np.linspace(0, s.length, 25))[None, :]
        self.assertLess(max(line_fit(samples)[0][0], arc_fit(samples)[0][0]), 60)

    def test_two_ten_cell_arms_meet_at_one_right_angle(self):
        for path in ([(0, 0), (10, 0), (10, 10)],
                     [(x, (-1)**x*.5 if 0 < x < 10 else 0) for x in range(11)]
                     + [(10+(-1)**y*.5 if y < 10 else 10, y) for y in range(1, 11)]):
            hits = corners(path)
            self.assertEqual(len(hits), 1)
            self.assertGreater(hits[0]["right_angle_score"], 90)
            self.assertLess(abs(90-hits[0]["angle_deg"]), 4)
            self.assertTrue(all(9.5 <= length <= 11 for length in hits[0]["arms"]))
            self.assertLess(np.linalg.norm(np.array(hits[0]["pivot"])-[10, 0]), 1)
        self.assertFalse(corners([(0, 0), (8, 0), (8, 8)]))

    def test_rigid_oblique_joint_is_distinct_from_square(self):
        hit, = corners([(0, 0), (15, 0), (22.5, 15*np.sqrt(3)/2)])
        self.assertGreater(hit["score"], 90)
        self.assertLess(hit["right_angle_score"], 25)
        self.assertAlmostEqual(hit["angle_deg"], 120, delta=3)

    def test_ring_seam_and_duplicate_vertices(self):
        vertices = [(0, 0), (10, 0), (10, 10), (0, 10)]
        for i in range(4):
            path = vertices[i:] + vertices[:i]
            result = corners(path+[path[0], path[0]], closed=True)
            self.assertEqual(len(result), 4)
            self.assertTrue(all(m["right_angle_score"] >= 80 for m in result))
            for vertex in path:
                self.assertTrue(any(np.linalg.norm(np.array(m["pivot"])-vertex) < 1 for m in result))

    def test_world_orientation_and_reverse_traversal(self):
        z = np.array([0j, 16+0j, 16+12j])
        def check(points):
            return corners([(p.real, p.imag) for p in points])[0]
        reference = check(z)
        moved = check((z[::-1]*np.exp(.71j))+249+113j)
        self.assertAlmostEqual(reference["score"], moved["score"], delta=.1)
        self.assertAlmostEqual(reference["angle_deg"], moved["angle_deg"], delta=.1)
        self.assertAlmostEqual(reference["right_angle_score"], moved["right_angle_score"], delta=.1)

    def test_thirty_cells_and_unequal_arm_lengths(self):
        hit = max(matches([(0, 0), (40, 0)]), key=lambda m: m["span"])
        self.assertEqual((hit["model"], hit["span"], hit["score"]), ("line", 30, 100))
        elbow, = corners([(0, 0), (30, 0), (30, 11)])
        self.assertGreater(elbow["arms"][0], 25)
        self.assertLess(elbow["arms"][1], 12)
        self.assertGreater(elbow["right_angle_score"], 90)

    def test_priority_uses_full_measured_length(self):
        hits = matches([(0,0),(30,0),(30,11)])
        severity = [round(h["score"]*h["span"]**2,2) for h in hits]
        self.assertEqual(severity, [h["severity"] for h in hits])
        self.assertEqual(severity, sorted(severity, reverse=True))
        self.assertEqual(hits[0]["model"], "corner")

    def test_exact_axis_classification_and_priority(self):
        paths = [dict(points=p, kind="cliff", datum=0, closed=False) for p in
                 [[(0,0),(12,0)], [(0,30),(30,60)], [(0,70),(15,70),(15,82)],
                  [(x, 100 + (x % 2)) for x in range(31)]]]
        hits = review(paths)["matches"]
        self.assertTrue(any(h["axis_kind"] == "axis_line" for h in hits))
        self.assertTrue(any(h["axis_kind"] == "axis_right_angle" for h in hits))
        self.assertTrue(all(h["axis_kind"] is None for h in hits if h["chain"] in (1,3)))
        flags = [bool(h["axis_kind"]) for h in hits]
        self.assertEqual(flags, sorted(flags, reverse=True))
        self.assertTrue(all(h["severity"] == round(h["score"]*h["span"]**2, 2) for h in hits))

    def test_batch_checks_count_and_severity_and_paired_time(self):
        with tempfile.TemporaryDirectory() as folder:
            def save(name, data):
                path = Path(folder)/name
                path.write_text(json.dumps(data), encoding="utf-8")
                return path

            def run(name, seed, ms):
                return save(name, dict(seed_user=seed, params={"water": 55}, generation_ms=ms,
                                       stats={"hard_errors": 0}))

            def report(name, spans):
                hits = [dict(terrain="shore", score=90, span=n) for n in spans]
                return save(name, dict(hard_errors=0, contour_fit=dict(threshold=80,
                            single_span=[10,30], corner_arm=[10,30], matches=hits,
                            directed_runs={k:{"over_six":0} for k in ("shore","cliff")})))

            old, new = run("old", 17, 80), run("new", 17, 81)
            old_fit = report("old-fit", [10]*10)
            pair = [old, old_fit, new, report("new-fit", [30])]
            self.assertFalse(compare([pair])["passes"])  # One very long residual.
            pair[3] = report("new-fit", [10]*3)
            self.assertFalse(compare([pair])["passes"])  # Complete run slowed.
            times = [(run("old-a",17,83), run("new-a",17,83)),
                     (run("old-b",17,81), run("new-b",17,80))]
            self.assertTrue(compare([pair],times)["passes"])
            equal=[*pair[:3],report("exact-half",[10]*5)]
            self.assertFalse(compare([equal],times)["passes"])
            below=report("under-half",[10]*4)
            self.assertTrue(compare([[*pair[:3],below]],times)["passes"])
            data=json.loads(below.read_bytes())
            data["contour_fit"]["directed_runs"]["cliff"]["over_six"]=1
            below.write_text(json.dumps(data),encoding="utf8")
            self.assertFalse(compare([[*pair[:3],below]],times)["passes"])
            with self.assertRaises(ValueError):
                compare([pair],[(old,run("wrong",19,75))])
            # A change in what counts as a site would turn a detector change
            # into a fictitious improvement in the generated terrain itself.
            def revised(path, actionable):
                data = json.loads(path.read_bytes())
                data["contour_fit"]["actionable"] = actionable
                path.write_text(json.dumps(data), encoding="utf-8")
            revised(pair[3], [])
            with self.assertRaisesRegex(ValueError, "legacy"):
                compare([pair])
            revised(pair[1], [])
            both = compare([pair])
            self.assertEqual(both["after"]["matches"], 0)
            self.assertIsNone(both["contour_target_met"])

    def test_no_join_across_missing_ports(self):
        segments = [[(0, 0), (12, 0)], [(12, 0), (12, 12)]]
        separate = [{"points": p, "kind": "cliff", "datum": i*4, "closed": False}
                    for i, p in enumerate(segments)]
        result = review(separate+[dict(points=[(0,0),(4,0)],kind="shore",datum=0,closed=False)])
        self.assertFalse(any(m["model"] == "corner" for m in result["matches"]))
        self.assertEqual(result["traced_cells"], {"cliff": 24.})
        self.assertEqual(matches([(0, 0), (0, 0)]), [])

    def test_ramp_attribution_at_a_closed_chain_seam(self):
        points = [(0,0),(0,2),(0,3),(0,5),(0,10),(10,10),
                  (10,0),(5,0),(3,0),(2,0),(0,0)]
        path = dict(kind="cliff", datum=4, points=points, closed=True,
                    ramp_spans=[dict(first=0,last=3,middle_cells=0),
                                dict(first=7,last=10,middle_cells=0)])
        result = review([path])
        turns = [h for h in result["matches"] if h["model"] == "corner"]
        seam = min(turns, key=lambda h: np.linalg.norm(h["pivot"]))
        opposite = min(turns, key=lambda h: np.linalg.norm(np.asarray(h["pivot"])-[10,10]))
        self.assertEqual(seam["ramp_ids"], [0,1])
        self.assertEqual(seam["axis_kind"], "axis_right_angle")
        self.assertEqual(opposite["ramp_ids"], [])


if __name__ == "__main__":
    unittest.main()
