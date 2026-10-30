import base64
from pathlib import Path
import struct
import tempfile
import unittest

from CheckTerrain import lzo1x, lcw, map_cells


class MapImportTests(unittest.TestCase):
    def test_literals(self):
        self.assertEqual(lzo1x(bytes([21]) + b"abcd" + bytes([17, 0, 0]), 4), b"abcd")

    def test_bridge_overlay_decoder_overlap_and_run(self):
        self.assertEqual(lcw(b"\x84abcd\x10\x01\x80"), b"abcddddd")
        self.assertEqual(lcw(b"\xfe\x00\x20\xed\x80"), bytes([237]) * 8192)

    def test_overlapping_match(self):
        self.assertEqual(lzo1x(bytes([21]) + b"abcd" + bytes([96, 0, 17, 0, 0]), 8), b"abcddddd")

    def test_rejects_malformed_blocks(self):
        for data in (b"", b"\x11\0", b"\x15abcd\x11\0\0x", b"\x40\0\x11\0\0"):
            with self.subTest(data=data), self.assertRaises(ValueError):
                lzo1x(data, 4)
        with self.assertRaises(ValueError):
            lzo1x(bytes([21]) + b"abcd" + bytes([17, 0, 0]), 3)

    def test_import_record_coordinates_and_numeric_section_order(self):
        raw = struct.pack("<HHIBBB", 80, 81, 493, 2, 4, 0)
        block = bytes([17 + len(raw)]) + raw + bytes([17, 0, 0])
        text = base64.b64encode(struct.pack("<HH", len(block), len(raw)) + block).decode()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "测试地图.yrm"
            path.write_text("[Map]\nSize=0,0,80,80\nTheater=SNOW\n[IsoMapPack5]\n2=" + text[12:] + "\n1=" + text[:12] + "\n")
            theater, cells = map_cells(path)
            self.assertEqual(theater, 1)
            self.assertEqual(cells, "80 80 0\n80 81 493 2 4 -1\n")


if __name__ == "__main__":
    unittest.main()
