"""Freeze the teaching map and native water-cliff/wood-head metadata read only."""
from pathlib import Path
import argparse
import hashlib
import json
import struct

from CheckTerrain import map_cells
from PrepareRoadFixtures import mix
from ReviewTerrainQuality import assets

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    args = parser.parse_args()
    _, text = map_cells(args.map)
    paths, *_ = assets()
    rows = [text.splitlines()[0]]
    ramps = {}
    for line in text.splitlines()[1:]:
        r = list(map(int, line.split()))
        key = r[2], r[3]
        if key not in ramps:
            path = paths[r[2]]
            data = path.read_bytes() if path.exists() else b""
            offset = struct.unpack_from("<I", data, 16 + 4 * r[3])[0] if data else 0
            ramps[key] = data[offset + 42] if offset else 0
        r[5] = ramps[key]
        rows.append(" ".join(map(str, r)))
    text = "\n".join(rows) + "\n"
    fixture = ROOT / "MapGenerator/Tests/Fixtures/WaterCliffs"
    fixture.mkdir(parents=True, exist_ok=True)
    (fixture / "reference.state").write_text(text, encoding="utf-8")
    native = mix(mix((args.map.parent / "ra2.mix").read_bytes())("temperat.mix"))
    tiles = ROOT / "Release/MapGenerator-master/Tile资源/温和"
    hashes = {}
    for slot in (2, 5):
        name = f"ovrpsb{slot:02d}.tem"
        data = native(name)
        if not data:
            raise FileNotFoundError(name)
        (tiles / name).write_bytes(data)
        hashes[name] = hashlib.sha256(data).hexdigest()
    (fixture / "source.json").write_text(json.dumps({
        "path": str(args.map), "sha256": hashlib.sha256(args.map.read_bytes()).hexdigest(),
        "tmp": hashes, "hidden_back_shore_cells": [[49, 69], [99, 98], [116, 70]],
    }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Frozen teaching map ({len(text.splitlines()) - 1} cells); original unchanged.")


if __name__ == "__main__":
    main()
