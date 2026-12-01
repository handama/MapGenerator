"""Summarize complete-map audits and render the areas most likely to repeat."""
from __future__ import annotations

import argparse
import configparser
from collections import Counter
import hashlib
import importlib.util
import json
from pathlib import Path
import struct

from PIL import Image


ROOT = Path(__file__).resolve().parents[2]
CONTOUR_CAPTIONS = {
    "direction_run": "straight run",
    "sustained_direction": "direction score %",
    "broad_heading": "long straight or smooth arc",
    "medium_heading": "nearly straight cliff reach",
    "tiny_enclosed_floor": "enclosed cliff floor",
    "pattern_run": "repeated pattern",
    "geometry_run": "repeated shape",
    "corner_repeat": "repeated corner pairs",
    "strip_repeat": "repeated strip",
    "narrow_return": "narrow return depth",
    "water_horizontal_repeat": "repeated water cliff",
    "horizontal_repeat": "repeated dry cliff",
}


def assets():
    directory = next(p for p in (ROOT / "MapGenerator").iterdir() if (p / "temperatmd.ini").exists())
    ini = configparser.ConfigParser(strict=False, interpolation=None, inline_comment_prefixes=(";",))
    ini.read(directory / "temperatmd.ini", encoding="latin1")
    paths, starts = [], {}
    for index in range(1000):
        section = f"TileSet{index:04d}"
        count = ini.getint(section, "TilesInSet", fallback=0)
        starts[index] = len(paths)
        prefix = ini.get(section, "FileName", fallback="")
        paths.extend(ROOT / "Release/MapGenerator-master/Tile资源/温和" / f"{prefix}{n+1:02d}.tem" for n in range(count))
    first = starts[ini.getint("General", "CliffSet")]
    ramps = starts[ini.getint("General", "SlopeSetPieces")]
    source = configparser.ConfigParser(strict=False, interpolation=None)
    source.read(ROOT / "Release/ConnectedTileDrawer.ini", encoding="utf-8-sig")
    links = {}
    for section in source.sections():
        if not section.startswith("CliffSet."):
            continue
        ends = []
        for end in range(2):
            x, y = map(int, source.get(section, f"ConnectionPoint{end}").split(","))
            direction = source.getint(section, f"ConnectionPoint{end}.Direction") // 2
            side = 1 if source.get(section, f"ConnectionPoint{end}.Side").lower() == "front" else 2
            ends.append((x, y, direction, side))
        for slot in source.get(section, "TileIndices").split(","):
            links[int(slot) + 1] = ends
    return paths, first, ramps, links


def inspect(path, paths, first, ramps, links):
    rows = {tuple(row[:2]): row[2:] for row in (list(map(int, line.split())) for line in path.read_text().splitlines())}
    cache = {}

    def geometry(tile):
        if tile not in cache:
            data = paths[tile].read_bytes()
            width, height = struct.unpack_from("<ii", data)
            frames = {}
            for sub in range(width * height):
                offset = struct.unpack_from("<I", data, 16 + 4 * sub)[0]
                if offset:
                    frames[sub] = data[offset + 40]
            cache[tile] = width, frames
        return cache[tile]

    water_first = next((i for i, asset in enumerate(paths) if asset.stem.lower() == "wcliff01"), -1000)
    pieces, piece_tiles, seen = [], [], set()
    ramp_cells = []
    for (x, y), (tile, sub, level, slope) in rows.items():
        if ramps <= tile < ramps + 10:
            ramp_cells.append((x, y))
        if first <= tile < first + 40:
            slot = tile - first + 1
        elif water_first <= tile < water_first + 22:
            slot = tile - water_first + 1
        else:
            continue
        width, frames = geometry(tile)
        anchor = x - sub % width, y - sub // width, tile, level - frames[sub]
        if anchor in seen:
            continue
        seen.add(anchor)
        ax, ay, _, datum = anchor
        if all((ax + s % width, ay + s // width) not in rows or rows[ax + s % width, ay + s // width][:3] == [tile, s, datum + z] for s, z in frames.items()):
            pieces.append((ax, ay, slot, datum))
            piece_tiles.append(tile)
    offsets = ((0, -1), (1, 0), (0, 1), (-1, 0))
    ports = {}
    for index, (x, y, slot, datum) in enumerate(pieces):
        for end, (ex, ey, direction, side) in enumerate(links[slot]):
            ports[x + ex, y + ey, direction, side, datum] = index, end

    def neighbour(index, end):
        x, y, slot, datum = pieces[index]
        ex, ey, direction, side = links[slot][end]
        dx, dy = offsets[direction]
        return ports.get((x + ex + dx, y + ey + dy, direction ^ 2, side, datum))

    starts = [(index, end) for index in range(len(pieces)) for end in range(2) if neighbour(index, end) is None]
    starts.extend((index, 0) for index in range(len(pieces)))
    visited, maximum, focus = set(), 0, None
    skip = {29, 30, 33, 34, 39, 40}
    for index, incoming in starts:
        previous, length = None, 0
        while index not in visited:
            visited.add(index)
            x, y, slot, _ = pieces[index]
            if slot not in skip:
                length = length + 1 if previous == slot else 1
                previous = slot
                if length > maximum:
                    maximum, focus = length, (x, y)
            following = neighbour(index, incoming ^ 1)
            if following is None:
                break
            index, incoming = following
    if maximum < 3 and ramp_cells:
        # Review real ramp/cliff junctions when there is no conspicuous run.
        focus = max(ramp_cells, key=lambda p: sum(abs(x-p[0]) <= 5 and abs(y-p[1]) <= 5 for x, y, _, _ in pieces))
    if focus is None:
        focus = pieces[len(pieces) // 2][:2] if pieces else next(iter(rows))
    counts = {str(slot): sum(piece[2] == slot for piece in pieces) for slot in (1, 2, 21, 22)}
    water_counts = {str(slot): sum(piece[2] == slot and water_first <= tile < water_first + 22
                                  for piece, tile in zip(pieces, piece_tiles)) for slot in (1, 2, 21, 22)}
    return {"focus": list(focus), "same_tile_run_across_caps": maximum, "corner_counts": counts,
            "water_corner_counts": water_counts, "cliff_images": len(pieces)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=ROOT / "MapGenerator/Release/AutonomousTerrainQA")
    args = parser.parse_args()
    paths, first, ramps, links = assets()
    spec = importlib.util.spec_from_file_location("terrain_framework", ROOT / "MapGenerator/Tests/RenderFramework.py")
    renderer = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(renderer)
    records, pictures = [], []
    for report in sorted(args.directory.glob("*.json")):
        if report.name == "review-summary.json":
            continue
        dump = report.with_suffix(".txt")
        if not dump.exists():
            continue
        audit = json.loads(report.read_text(encoding="utf-8"))
        if "hard_errors" not in audit:
            continue
        style = inspect(dump, paths, first, ramps, links)
        warnings = [issue for issue in audit.get("issues", ())
                    if issue["code"].startswith(("shore_", "cliff_"))
                    and issue["code"].split("_", 1)[1] in CONTOUR_CAPTIONS]
        caption = f"{dump.stem} | hard={audit['hard_errors']} | run={style['same_tile_run_across_caps']}"
        samples = []
        for domain in ("shore", "cliff"):
            issue = max((entry for entry in warnings if entry["code"].startswith(domain + "_")),
                        key=lambda entry: (entry["actual"] / max(1, entry["expected"]), entry["actual"]),
                        default=None)
            if issue:
                samples.append(issue)
                x, y = issue["x"], issue["y"]
                label = CONTOUR_CAPTIONS[issue["code"].split("_", 1)[1]]
                detail = f"{caption} | {domain} {label} {issue['actual']}/{issue['expected']}"
                pictures.append(renderer.view(dump, x, y, 8, detail, [(x, y)]))
        if samples:
            style["focus"] = [samples[0]["x"], samples[0]["y"]]
        else:
            x, y = style["focus"]
            pictures.append(renderer.view(dump, x, y, 8, caption, [(x, y)]))
        records.append({"map": dump.name, "hard_errors": audit["hard_errors"], **style,
                        "contour_warning_counts": dict(Counter(issue["code"] for issue in warnings)),
                        "contour_samples": samples, "dump_sha256": hashlib.sha256(dump.read_bytes()).hexdigest()})
    if not records:
        raise SystemExit("No complete-map audit outputs were found.")
    sheet = Image.new("RGB", (920 * 4, 610 * ((len(pictures) + 3) // 4)), (28, 34, 38))
    for index, picture in enumerate(pictures):
        sheet.paste(picture, ((index % 4) * 920, (index // 4) * 610))
    sheet.save(args.directory / "review-contact-sheet.png")
    summary = {"theater": "TEMPERATE", "maps": len(records), "hard_errors": sum(r["hard_errors"] for r in records), "records": records}
    (args.directory / "review-summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Reviewed {summary['maps']} maps; hard errors: {summary['hard_errors']}; strongest identical run: {max(r['same_tile_run_across_caps'] for r in records)}")
    return bool(summary["hard_errors"])


if __name__ == "__main__":
    raise SystemExit(main())
