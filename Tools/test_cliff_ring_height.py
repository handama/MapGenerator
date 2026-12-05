"""Regression for a real TMP-backed, port-closed cliff height hole."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
FIXTURE = ROOT / 'MapGenerator/Tests/Fixtures/CliffRingHeight/4001577844-crop.txt'
CHECKER = ROOT / 'MapGenerator/Tools/CheckTerrain.py'


class CliffRingHeightTest(unittest.TestCase):
    def audit(self, replacements=None, fixture=FIXTURE, theater='temperate'):
        lines = fixture.read_text().splitlines()
        replacements = replacements or {}
        for i in range(1, len(lines)):
            fields = list(map(int, lines[i].split()))
            if tuple(fields[:2]) in replacements:
                fields[2:] = replacements[tuple(fields[:2])]
                lines[i] = ' '.join(map(str, fields))
        with tempfile.TemporaryDirectory() as directory:
            state = Path(directory) / 'input.txt'
            report = Path(directory) / 'report.json'
            state.write_text('\n'.join(lines) + '\n')
            result = subprocess.run([sys.executable, str(CHECKER), str(state), '--report', str(report),
                                     '--theater', theater],
                                    cwd=ROOT, capture_output=True, text=True)
            self.assertIn(result.returncode, (0, 1), result.stdout + result.stderr)
            return [item for item in json.loads(report.read_text())['issues']
                    if item['code'] == 'cliff_ring_high_plane']

    def test_original_corner_and_valid_controls(self):
        issues = self.audit()
        self.assertEqual([(i['x'], i['y'], i['expected'], i['actual'], i['hard']) for i in issues],
                         [(194, 147, 6, 2, True)])
        # The same inward-facing closed ring on a genuine upper plane is a
        # normal depression; the diagonal and both sides have level 6.
        self.assertEqual(self.audit({p: [0, 0, 6, 0] for p in
                                     ((195, 147), (194, 148), (195, 148))}), [])
        # A one-level slope based at the lower datum cannot support a
        # corner four levels above it.
        self.assertEqual(len(self.audit({(195, 147): [0, 0, 2, 1]})), 1)
        # Opening another section of the contour does not support this
        # corner's still-exposed high side.
        self.assertEqual(len(self.audit({(193, 146): [0, 0, 2, 0]})), 1)

    def test_open_upper_corner_uses_contacting_slope_vertices(self):
        fixture = FIXTURE.with_name('3220984450-crop.txt')
        def issues(replacements=None):
            return [i for i in self.audit(replacements, fixture, 'snow')
                    if (i['x'], i['y']) == (221, 115)]

        self.assertEqual(len(issues()), 1)
        # East neighbour's west edge is corners 0 and 3. Ramp 3 raises
        # both to level 6; ramp 1 raises only the opposite edge instead.
        self.assertEqual(issues({(222, 115): [0, 0, 5, 3]}), [])
        self.assertEqual(len(issues({(222, 115): [0, 0, 5, 1]})), 1)


if __name__ == '__main__':
    unittest.main()
