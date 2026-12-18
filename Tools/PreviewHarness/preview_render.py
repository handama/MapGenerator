#!/usr/bin/env python3
"""Render a generated-map .state dump to PNG with the real editor TMPs.

Two outputs per run:

  <name>.png            full isometric render of the map (default max
                        3000x2000, painter-sorted, real TMP art through the
                        same framework the terrain tests use)
  <name>-structure.png  classification diagram: ordinary land cliff / water
                        cliff / shore / water / ramp / LAT / bridge / ground
  <name>-levels.png     height band diagram (Level 0..12 colour scale) with the
                        water cells marked, so "a cliff meets the water" is
                        obvious at a glance

The classification ranges come from the sibling `<state>.json` written by
PreviewMaps.exe (generator tile-family bases). When that file is missing the
ranges are re-derived from temperatmd.ini exactly like the generator does.
A reusable classification table is written to `preview_render_classification.json`.
For a `*-rejected.state`, the sibling `*-rejected.audit.json` supplies hard
error coordinates for the red circles on the isometric render.

Two tile sources are supported (`--mode`):

  framework  (default) framework mode: the `fa2extra_` overlay from
             Release/fa2extra.mix, `NewMarbleMadness` named sections,
             `CustomPalette`, and the `HeightBase` / `MMRampBase` framework art.
  normal     the ordinary theatre view: the base theatre INI and the original
             TMPs in Release/MapGenerator-master/Tile资源, drawing every cell
             with its own tile set art and palette and taking ordinary ramps
             from the `RampBase` set. No MarbleMadness substitution.

TMP / palette extraction and frame decoding for the framework mode are reused
from MapGenerator/Tests/RenderFramework.py (imported as a module); missing
assets are collected instead of aborting the run.
"""
from __future__ import annotations

import argparse
import configparser
import csv
import errno
import importlib.util
import json
import struct
import sys
from collections import OrderedDict
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

def project_root():
    """<repo> for the scripts, and for the frozen window too.

    MapGeneratorGUI.exe lives in <repo>/MapGenerator/Release, while a bundled
    module's __file__ points into the extraction folder, so the two cases need
    different anchors.
    """
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parents[2]
    return Path(__file__).resolve().parents[3]


ROOT = project_root()
HARNESS_OUTPUT = ROOT / "MapGenerator/Release/PreviewHarness"
TILE_ROOT = ROOT / "Release/MapGenerator-master/Tile资源"
THEATER_TILE_FOLDERS = {"temperate": "温和", "snow": "雪地"}
THEATER_EXTENSIONS = {"temperate": "tem", "snow": "sno"}

# ---------------------------------------------------------------------------
# Colours used by the structure diagram. Kept in one place so the table can be
# written out for reuse.
# ---------------------------------------------------------------------------
CATEGORY_COLORS = OrderedDict([
    ("cliff",       (226, 87, 76)),    # ordinary land cliff set
    ("water_cliff", (255, 140, 66)),   # native cliff/water set
    ("shore",       (242, 193, 78)),   # coast pieces
    ("waterfall",   (155, 93, 229)),   # four waterfall families
    ("water",       (46, 134, 193)),   # ordinary water surface
    ("ramp",        (88, 214, 141)),   # cliff ramps / slope set pieces
    ("slope",       (80, 180, 200)),   # ordinary single-level slope tiles
    ("lat",         (166, 172, 175)),  # LAT transition pieces
    ("bridge",      (141, 110, 99)),   # road / wood bridge sets
    ("water_caves", (120, 66, 18)),
    ("ground",      (58, 64, 70)),     # ordinary ground / green ground
])
CATEGORY_ORDER = [
    "water_cliff", "cliff", "shore", "waterfall", "water", "bridge",
    "ramp", "slope", "lat", "water_caves", "ground",
]
CATEGORY_LABELS = {
    "cliff": "land cliff",
    "water_cliff": "water cliff",
    "shore": "shore",
    "waterfall": "waterfall",
    "water": "water",
    "ramp": "cliff ramp",
    "slope": "ground slope",
    "lat": "LAT",
    "bridge": "bridge",
    "water_caves": "water cave",
    "ground": "ground",
}


def load_framework():
    """Import the terrain tests' real-TMP renderer."""
    spec = importlib.util.spec_from_file_location(
        "terrain_render_framework", ROOT / "MapGenerator/Tests/RenderFramework.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def theater_ini_directory():
    for candidate in sorted((ROOT / "MapGenerator").iterdir()):
        if candidate.is_dir() and (candidate / "temperatmd.ini").is_file():
            return candidate
    raise SystemExit("could not find the theatre INI directory under MapGenerator")


def decode_frame(data, name, sub, palette):
    """Decode one TMP sub-frame the same way RenderFramework.pieces does."""
    if len(data) < 20 + 4 * sub:
        raise FileNotFoundError(errno.ENOENT, f"{name} has no sub-frame {sub}", name)
    offset = struct.unpack_from("<I", data, 16 + 4 * sub)[0]
    if not offset:
        return []
    if offset + 952 > len(data):
        raise FileNotFoundError(errno.ENOENT, f"{name} sub-frame {sub} is truncated", name)
    header = struct.unpack_from("<9i", data, offset)
    raw = data[offset + 52:offset + 952]
    image = Image.new("P", (60, 30))
    image.putpalette(palette)
    mask = Image.new("L", (60, 30))
    k = 0
    for y in range(30):
        width = 4 * (y + 1) if y < 15 else 4 * (29 - y)
        for x in range(30 - width // 2, 30 + width // 2):
            value = raw[k]
            image.putpixel((x, y), value)
            mask.putpixel((x, y), 255 if value else 0)
            k += 1
    result = [(image.convert("RGB"), mask, 0, 0)]
    if data[offset + 36] & 1:
        width, height = header[7], header[8]
        if 0 < width < 2000 and 0 < height < 2000:
            start = offset + header[2]
            if start + width * height > len(data):
                raise FileNotFoundError(
                    errno.ENOENT, f"{name} sub-frame {sub} extra image is truncated", name)
            extra = Image.frombytes("P", (width, height), data[start:start + width * height])
            extra.putpalette(palette)
            extra_mask = extra.point(lambda value: 255 if value else 0, "L")
            result.append((extra.convert("RGB"), extra_mask,
                           header[5] - header[0], header[6] - header[1]))
    return result


class PlainTheater:
    """正常模式 tiles: the base theatre INI and the original TMP files.

    Every cell is drawn with the art and palette of its own tile set, so the
    `fa2extra_` overlay, `NewMarbleMadness` sections and the `HeightBase` /
    `MMRampBase` framework art are all skipped. Ordinary ramps use the
    theatre's own `RampBase` set, which holds the same pieces the framework
    render takes from `MMRampBase`.
    """

    mode = "normal"

    def __init__(self, theater: str = "temperate"):
        self.theater = "snow" if str(theater).lower() == "snow" else "temperate"
        snow = self.theater == "snow"
        self.folder = TILE_ROOT / THEATER_TILE_FOLDERS[self.theater]
        self.extension = THEATER_EXTENSIONS[self.theater]
        self.cfg = configparser.ConfigParser(
            strict=False, interpolation=None, inline_comment_prefixes=(";",))
        self.cfg.read(theater_ini_directory() / ("snowmd.ini" if snow else "temperatmd.ini"),
                      encoding="latin1")
        self.missing = set()
        self.paths = []
        self.flat = []
        self._palette = None
        self._frames = {}
        self._bridge = None
        flat_sets = {self.cfg.getint("General", key, fallback=-1) for key in (
            "ClearTile", "RoughTile", "SandTile", "GreenTile", "PaveTile", "MiscPaveTile",
            "ClearToRoughLat", "ClearToSandLat", "ClearToGreenLat", "ClearToPaveLat")}
        for index in range(1000):
            section = f"TileSet{index:04d}"
            if not self.cfg.has_section(section):
                continue
            count = self.cfg.getint(section, "TilesInSet", fallback=0)
            if count <= 0:
                continue
            name = self.cfg.get(section, "FileName", fallback="").strip().lower()
            flat = not self.cfg.has_option(section, "MarbleMadness") and (
                index in flat_sets
                or self.cfg.getboolean(section, "Morphable", fallback=False)
                or name.endswith("lat"))
            self.paths.extend(self.folder / f"{name}{k + 1:02d}.{self.extension}"
                              for k in range(count))
            self.flat.extend([flat] * count)
        ramp_set = self.cfg.getint("General", "RampBase", fallback=-1)
        self.ramp_prefix = self.cfg.get(f"TileSet{ramp_set:04d}", "FileName", fallback="").strip().lower() \
            if ramp_set >= 0 else ""
        self.ramp_count = self.cfg.getint(f"TileSet{ramp_set:04d}", "TilesInSet", fallback=0) \
            if ramp_set >= 0 else 0

    def palette(self):
        if self._palette is None:
            candidates = [self.folder / "isotem.pal", self.folder / "isosno.pal",
                          TILE_ROOT / THEATER_TILE_FOLDERS["temperate"] / "isotem.pal"]
            for path in candidates:
                if path.is_file():
                    self._palette = [min(255, value * 4) for value in path.read_bytes()]
                    break
            else:
                raise FileNotFoundError(errno.ENOENT, "no theatre palette", str(candidates[0]))
        return self._palette

    def pieces(self, tile, sub, level=0, ramp=0):
        tile = 0 if tile == 65535 else tile
        if tile < 0 or tile >= len(self.paths):
            raise FileNotFoundError(errno.ENOENT, f"tile {tile} is outside the theatre", str(tile))
        path = self.paths[tile]
        if ramp and self.flat[tile] and 1 <= ramp <= self.ramp_count:
            path = self.folder / f"{self.ramp_prefix}{ramp:02d}.{self.extension}"
            sub = 0
        key = (str(path), sub)
        frames = self._frames.get(key)
        if frames is None:
            if not path.is_file():
                self.missing.add(path.name)
                raise FileNotFoundError(errno.ENOENT, "missing theatre TMP", str(path))
            frames = decode_frame(path.read_bytes(), path.name, sub, self.palette())
            self._frames[key] = frames
        return frames

    def bridge_overlay_frame(self, overlay, index):
        # The bridge SHP frames are the same original art in both modes.
        if self._bridge is None:
            self._bridge = load_framework()
        return self._bridge.bridge_overlay_frame(overlay, index)


def read_state(path: Path):
    lines = path.read_text(errors="replace").splitlines()
    if not lines:
        raise SystemExit(f"empty state file: {path}")
    header = [int(v) for v in lines[0].split()]
    width, height, base = header[0], header[1], header[2]
    cells = {}
    for line in lines[1:]:
        if not line.strip():
            continue
        row = [int(v) for v in line.split()]
        if len(row) < 6:
            continue
        cells[(row[0], row[1])] = {
            "tile": row[2], "sub": row[3], "level": row[4], "ramp": row[5],
            "locked": row[6] if len(row) > 6 else 0,
            "mark": row[7] if len(row) > 7 else 0,
            "overlay": row[8] if len(row) > 8 else -1,
            "overlay_data": row[9] if len(row) > 9 else 0,
        }
    return width, height, base, cells


def read_rejection_points(state: Path):
    if not state.stem.endswith("-rejected"):
        return None
    path = state.with_suffix(".audit.json")
    try:
        audit = json.loads(path.read_text(encoding="utf-8"))
        return [(issue["x"], issue["y"]) for issue in audit["issues"] if issue["hard"]]
    except (OSError, ValueError, TypeError, KeyError) as error:
        print(f"could not annotate rejected state: {error}", file=sys.stderr)
        return None


# ---------------------------------------------------------------------------
# Tile classification
# ---------------------------------------------------------------------------
def tile_set_bases(cfg):
    """Running tile index at each TileSet section, the way the generator's
    LoadTheaterTiles does it (sum of TilesInSet before the named section)."""
    bases = {}
    total = 0
    for i in range(1000):
        section = f"TileSet{i:04d}"
        count = cfg.getint(section, "TilesInSet", fallback=0)
        id_name = cfg.get(section, "SetName", fallback="").strip().lower()
        bases.setdefault(id_name, total)
        total += count
    return bases, total


def general_key(cfg, key):
    return cfg.getint("General", key, fallback=-1)


def families_from_json(info):
    families = []
    for entry in info.get("families", []):
        try:
            families.append({
                "name": entry["name"],
                "category": entry["category"],
                "base": int(entry["base"]),
                "count": int(entry["count"]),
                "_source": "json",
            })
        except (KeyError, TypeError, ValueError):
            continue
    return families


def families_from_ini(frame):
    cfg = frame.cfg
    general = {
        "CliffSet": 40,
        "WaterCliffs": 28,
        "ShorePieces": 42,
        "WaterSet": 14,
        "CliffRamps": 20,
        "SlopeSetPieces": 10,
        "SlopeSetPieces2": 20,
        "ClearToGreenLat": 16,
        "ClearToRoughLat": 16,
        "ClearToSandLat": 16,
        "ClearToPaveLat": 16,
        "BridgeSet": 16,
        "WoodBridgeSet": 16,
        "WaterCaves": 4,
        "DestroyableCliffs": 2,
        "RampBase": 20,
        "GreenTile": 1,
        "ClearTile": 1,
        "RoughTile": 1,
        "SandTile": 1,
    }
    category = {
        "CliffSet": "cliff", "WaterCliffs": "water_cliff", "ShorePieces": "shore",
        "WaterSet": "water", "CliffRamps": "ramp", "SlopeSetPieces": "ramp",
        "SlopeSetPieces2": "ramp", "RampBase": "ramp",
        "ClearToGreenLat": "lat", "ClearToRoughLat": "lat",
        "ClearToSandLat": "lat", "ClearToPaveLat": "lat",
        "BridgeSet": "bridge", "WoodBridgeSet": "bridge",
        "WaterCaves": "water_caves", "DestroyableCliffs": "cliff",
        "GreenTile": "ground", "ClearTile": "ground",
        "RoughTile": "ground", "SandTile": "ground",
    }
    families = []
    for key, count in general.items():
        set_index = general_key(cfg, key)
        if set_index < 0:
            continue
        # The generator resolves the section NUMBER to the running tile index.
        base = section_base(cfg, set_index)
        if base < 0:
            continue
        families.append({
            "name": key, "category": category.get(key, "ground"),
            "base": base, "count": count, "_source": "ini",
        })
    for key, name in (("WaterfallEast", "waterfall_east"),
                      ("WaterfallWest", "waterfall_west"),
                      ("WaterfallSouth", "waterfall_south"),
                      ("WaterfallNorth", "waterfall_north")):
        set_index = general_key(cfg, key)
        base = section_base(cfg, set_index) if set_index >= 0 else -1
        if base >= 0:
            families.append({"name": name, "category": "waterfall",
                             "base": base, "count": 4, "_source": "ini"})
    return families


def section_base(cfg, set_index):
    total = 0
    for i in range(1000):
        if i == set_index:
            return total
        total += cfg.getint(f"TileSet{i:04d}", "TilesInSet", fallback=0)
    return -1


def classify(tile, families):
    for family in families:
        base, count = family["base"], family["count"]
        if base >= 0 and count > 0 and base <= tile < base + count:
            category = family["category"]
            if category in CATEGORY_COLORS:
                return category, family["name"]
            return "ground", family["name"]
    return "ground", ""


def merge_families(json_families, ini_families):
    """Prefer the generator's own numbers; fill gaps from the INI."""
    merged = list(json_families)
    have = {f["name"] for f in merged}
    for family in ini_families:
        if family["name"] not in have:
            merged.append(family)
    return merged


# ---------------------------------------------------------------------------
# Isometric geometry helpers
# ---------------------------------------------------------------------------
CELL_W = 60
CELL_H = 30


def iso_origin(x, y, level):
    # These are file coordinates. The native loader transposes them before
    # MapRenderDraw::ScreenX projects editor coordinates using y - x.
    return (x - y) * (CELL_W // 2), (x + y) * (CELL_H // 2) - level * 15


def sort_key(item):
    (x, y), _ = item
    return (x + y, x)


def font(size):
    for name in ("arial.ttf", "segoeui.ttf", "tahoma.ttf"):
        try:
            return ImageFont.truetype(f"C:/Windows/Fonts/{name}", size)
        except OSError:
            continue
    return ImageFont.load_default()


def fit(image, max_width, max_height):
    if image.width <= max_width and image.height <= max_height:
        return image
    scale = min(max_width / image.width, max_height / image.height)
    size = (max(1, int(image.width * scale)), max(1, int(image.height * scale)))
    return image.resize(size, Image.LANCZOS)


def draw_path_plan(draw, size, directory, project):
    """Use only plan snapshots, including explicitly requested late additions."""
    late = directory.name == "supplement" and (directory.parent / "planned-path-nodes.tsv").exists()
    original = directory.parent if late else directory
    attached = (original / "attached-path-nodes.tsv").exists()
    complete = (original / "plan-trails-unfilled.state").exists()
    prefix = "attached" if attached and not (late or complete) else "planned"
    if not (directory / f"{prefix}-path-nodes.tsv").exists() and (directory / "requested-path-nodes.tsv").exists():
        prefix = "requested"

    def prior_ids(file, key):
        if not late or not (original / file).exists():
            return set()
        with (original / file).open(encoding="utf-8") as stream:
            return {row[key] for row in csv.DictReader(stream,delimiter="\t")}

    prior_sections = prior_ids("confirmed-path-sections.tsv","section")
    prior_spans = prior_ids("planned-ground-bridges.tsv","node")
    accent = (228, 102, 232, 255)

    def rows(name):
        with (directory / f"{prefix}-path-{name}.tsv").open(encoding="utf-8") as stream:
            yield from csv.DictReader(stream, delimiter="\t")

    nodes = {n["node"]: n for n in rows("nodes")}
    users = {}
    with (directory / f"{prefix}-routes.tsv").open(encoding="utf-8") as stream:
        for use in csv.DictReader(stream, delimiter="\t"):
            users.setdefault(use["section"], set()).add(use["route"])
    guides = {}
    for row in rows("guide"):
        guides.setdefault(row["section"], []).append((int(row["x"]), int(row["y"])))
    ink = (16, 37, 52, 255)
    levels = {}
    passages = {}
    banks = original / "after-clearance-water.tsv"
    if not banks.exists():
        banks = original / "planned-water.tsv"
    if not banks.exists():
        banks = original / "fixture-water.tsv"
    water = {}
    if banks.exists():
        with banks.open(encoding="utf-8") as stream:
            water = {(int(r["x"]),int(r["y"])):int(r["level"]) for r in csv.DictReader(stream,delimiter="\t")}
        for (x,y),level in water.items():
            cx,cy = project(x,y,level)
            draw.polygon([(cx-30,cy),(cx,cy-15),(cx+30,cy),(cx,cy+15)], fill=(26,121,186,160))
    if attached or late or complete:
        for mouth in rows("mouths") if (directory / f"{prefix}-path-mouths.tsv").exists() else ():
            if nodes[mouth["node"]]["kind"] in ("ramp","bridge"):
                passages.setdefault(mouth["node"], []).append(mouth)
    # Draw only geometry available before confirmation and ordinary paving.
    rim = original / "after-clearance.txt"
    if not rim.exists():
        rim = original / "before-clearance.txt"
    if not rim.exists():
        rim = original / "before-support.txt"
    if rim.exists():
        lines = iter(rim.read_text(encoding="ascii").splitlines())
        for header in lines:
            _, _, low, loop, count = header.split()
            points = [list(map(int, next(lines).split())) for _ in range(int(count))]
            wet = next((water[(x+dx,y+dy)] for x,y,d in points
                        for dx,dy in [((0,-1),(1,0),(0,1),(-1,0))[d]] if (x+dx,y+dy) in water),None)
            stroke = [project(x,y,wet if wet is not None else int(low)+4) for x,y,_ in points]
            if int(loop):
                stroke.append(stroke[0])
            draw.line(stroke, fill=(40, 67, 52, 208), width=4, joint="curve")
    # Show the selected support in its own plan coordinates, independently
    # of the original contours and of the later paved rim.
    raised = {}
    proposals = original / "path-support.tsv"
    if proposals.exists():
        with proposals.open(encoding="utf-8") as stream:
            for item in csv.DictReader(stream,delimiter="\t"):
                region = item.get("request",item["region"])
                source = original / f"support-{region}.txt"
                if not source.exists():
                    continue
                lines = iter(source.read_text(encoding="ascii").splitlines())
                for header in lines:
                    points = [list(map(int,next(lines).split())) for _ in range(int(header.split()[-1]))]
                    contour = [project(x,y,int(item["level"])) for x,y,_ in points]
                    draw.polygon(contour, fill=(81,204,124,120))
                    draw.line(contour+contour[:1],fill=(15,97,68,255),width=6,joint="curve")
                    raised["s"+region] = min(contour,key=lambda p:p[1])
    path_mouths = passages.copy()
    # The physical centerline is independent of any offset trail socket.
    # An access crossing may have no road node on either bank.
    spans = directory / "planned-ground-bridges.tsv"
    if spans.exists():
        with spans.open(encoding="utf-8") as stream:
            for span in csv.DictReader(stream, delimiter="\t"):
                index = span["node"]
                mouths = path_mouths.get(index)
                material = span.get("kind") or (mouths[0]["kind"] if mouths else "trail")
                ends = [dict(x=span[k+"-x"],y=span[k+"-y"],level=span["level"],kind=material)
                        for k in ("first","last")]
                if index not in nodes:
                    nodes[index] = dict(ends[0],kind="bridge",node=index)
                passages[index] = ends
    for section in rows("sections"):
        levels[section["section"]] = section["level"]
        line = [project(x, y, int(section["level"])) for x, y in guides[section["section"]]]
        if section["from"] == section["to"]:
            line.append(line[0])
        for key in ("from","to"):
            n = nodes[section[key]]
            if n["kind"] == "junction":
                line.insert(0 if key == "from" else len(line),project(int(n["x"]),int(n["y"]),int(n["level"])))
            if n["kind"] in ("ramp","bridge"):
                mouth, = [m for m in path_mouths[n["node"]] if m["section"] == section["section"]]
                line.insert(0 if key == "from" else len(line),
                            project(int(mouth["x"]),int(mouth["y"]),int(mouth["level"])))
        shared = len(users[section["section"]]) > 1
        draw.line(line, fill=ink, width=15 if shared else 9, joint="curve")
        if shared:
            draw.line(line, fill=(48, 236, 147, 255), width=11, joint="curve")
        color = (255, 190, 90, 255) if section["kind"] == "trail" else (104, 227, 255, 255)
        if late and section["section"] not in prior_sections:
            color = accent
        draw.line(line, fill=color, width=5, joint="curve")
    anchors = {i: project(int(n["x"]), int(n["y"]), int(n["level"])) for i,n in nodes.items()}
    names = {}
    heads = original / "planned-heads.tsv"
    high = set()
    if heads.exists():
        with heads.open(encoding="utf-8") as stream:
            high = {t["node"] for t in csv.DictReader(stream,delimiter="\t")}
    landings = set()
    for index,pair in passages.items():
        pair.sort(key=lambda m:int(m["level"]))
        a,b = [project(int(m["x"]),int(m["y"]),int(m["level"])) for m in pair]
        draw.line((a,b), fill=ink, width=12)
        span = nodes[index]["kind"] == "bridge"
        added = late and span and index not in prior_spans
        color = (253,226,87,255) if span else (255,118,96,255)
        draw.line((a,b), fill=accent if added else color, width=7)
        anchors[index] = ((a[0]+b[0])//2,(a[1]+b[1])//2)
        tag = "HW" if pair[0]["kind"]=="highway" else "TR"
        if span:
            kind = "high" if index in high else "low"
            names[index] = "ADD low" if added else f"{tag} {kind}"
        else:
            names[index] = f'{tag} {pair[0]["level"]}-{pair[1]["level"]}'
            for port in pair:
                dx,dy = ((0,-1),(1,0),(0,1),(-1,0))[int(port["facing"])]
                landings.add((int(port["x"])+dx,int(port["y"])+dy))

    def structure(index, tag, a, b, color):
        nodes[index] = dict(kind=tag)
        names[index] = tag
        anchors[index] = ((a[0]+b[0])//2,(a[1]+b[1])//2)
        draw.line((a,b), fill=ink, width=11)
        draw.line((a,b), fill=color, width=6)

    # Non-road fixtures are confirmed after the path draft, before paving.
    ramps = original / "confirmed-ramps.txt"
    if ramps.exists():
        with ramps.open(encoding="ascii") as stream:
            for i,r in enumerate(csv.DictReader(stream,delimiter=" ")):
                upper,lower = [(int(r[k+"-x"]),int(r[k+"-y"])) for k in ("high","low")]
                if upper in landings and lower in landings:
                    continue
                level = int(r["datum"])
                structure(f"r{i}",f"R {level}-{level+4}",project(*lower,level),project(*upper,level+4),
                          (185,244,126,255))
    shallow = original / "confirmed-water-bridges.tsv"
    if shallow.exists():
        ends = {}
        with shallow.open(encoding="utf-8") as stream:
            for bank in csv.DictReader(stream,delimiter="\t"):
                a,b = [(int(bank[k+"-x"]),int(bank[k+"-y"])) for k in ("entry","exit")]
                p,q = (project(*at,water.get(at,0)) for at in (a,b))
                ends.setdefault(bank["bridge"],[]).append(((p[0]+q[0])//2,(p[1]+q[1])//2))
        for k,(a,b) in ends.items():
            structure("w"+k,"Shallow",a,b,(75,248,236,255))
    for key,anchor in raised.items():
        nodes[key] = dict(kind="support")
        names[key] = "NEW #"+key[1:]
        anchors[key] = anchor
    labels = []
    for index, node in nodes.items():
        x, y = anchors[index]
        # Keep leaders for adjacent endpoints on their own side of the gap.
        offsets = ((-74,46), (74,-46), (-74,-46), (74,46), (0,-68), (0,68))
        def overlap(pos):
            u,v = pos
            other_labels = sum(abs(u-a)<102 and abs(v-b)<38 for a,b in labels)
            other_nodes = sum(abs(u-a)<64 and abs(v-b)<32 for a,b in anchors.values())
            return other_labels+other_nodes, (u-x)**2+(v-y)**2
        cx,cy = min(((x+a,y+b) for a,b in offsets if 54<=x+a<=size[0]-54 and 19<=y+b<=size[1]-19),
                    key=overlap,default=(x,y))
        labels.append((cx,cy))
        tag = ("JCT" if node["kind"] == "junction" else node["kind"].upper()) + " " + index
        tag = names.get(index,tag)
        draw.line((x, y, cx, cy), fill=ink, width=3)
        draw.ellipse((x-9, y-9, x+9, y+9), fill=(255, 198, 72, 255), outline=ink, width=3)
        draw.rounded_rectangle((cx-48, cy-16, cx+48, cy+16), radius=6, fill=ink)
        draw.text((cx, cy), tag, anchor="mm", font=font(16), fill=(255, 229, 165, 255))
    for section, routes in users.items():
        if len(routes) < 2:
            continue
        stations = guides[section]
        mid = stations[len(stations)//2]
        x,y = project(*mid, int(levels[section]))
        draw.rounded_rectangle((x-23,y-11,x+23,y+11), radius=7, fill=ink, outline=(48,236,147,255), width=2)
        draw.text((x,y), "S"+section, anchor="mm", font=font(14), fill=(182,255,202,255))


def draw_marks(image, cells, left, top, base_width, marks, audit_points=(), starting_areas=(), show_resources=False,
               cliff_direction_runs=(), path_plan=None):
    """Draw cell annotations on top of the rendered art (scaled with the image)."""
    if not marks and not audit_points and not starting_areas and not show_resources and not cliff_direction_runs and not path_plan:
        return image
    scale = image.width / float(base_width)
    overlay = Image.new("RGBA", image.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)
    fnt = font(max(14, int(CELL_H * 0.9 * scale)))
    area_ink = (111, 235, 249)
    edges = ((0, -1), (1, 0), (0, 1), (-1, 0))

    def diamond(x, y, level):
        ox, oy = iso_origin(x, y, level)
        ox, oy = (ox - left) * scale, (oy - top) * scale
        w, h = CELL_W * scale, CELL_H * scale
        return [(ox + w / 2, oy), (ox + w, oy + h / 2), (ox + w / 2, oy + h), (ox, oy + h / 2)]

    if path_plan:
        def center(x, y, level):
            poly = diamond(x, y, level)
            return round(poly[0][0]), round(poly[1][1])
        draw_path_plan(draw, image.size, path_plan, center)

    def minerals(cell):
        if 102 <= cell["overlay"] <= 121:
            return (255, 186, 30)
        if 27 <= cell["overlay"] <= 38:
            return (239, 118, 226)
        return None

    if show_resources:
        for (x, y), cell in cells.items():
            color = minerals(cell)
            if color is not None:
                alpha = 65 + 14 * min(11, cell["overlay_data"])
                draw.polygon(diamond(x, y, cell["level"]), fill=(*color, alpha))

    team_colors = {2: (255, 185, 100), 3: (190, 147, 255), 4: (117, 239, 157)}
    for number, area in enumerate(starting_areas, 1):
        team = area.get("team", 0)
        ink = team_colors.get(team, area_ink)
        footprint = set(map(tuple, area["cells"]))
        boundary = []
        for x, y in sorted(footprint.intersection(cells)):
            cell = cells[x, y]
            poly = diamond(x, y, cell["level"])
            if not show_resources or minerals(cell) is None:
                draw.polygon(poly, fill=(*ink, 35))
            for i, (dx, dy) in enumerate(edges):
                if (x + dx, y + dy) not in footprint:
                    boundary.append((poly[i], poly[(i + 1) % 4]))
        for edge in boundary:
            draw.line(edge, fill=(*ink, 255), width=2)
        center = (area["x"], area["y"])
        if center in cells:
            ox, oy = iso_origin(*center, cells[center]["level"])
            label = f"P{number} T{team}" if team else f"P{number}"
            draw.text(((ox - left + CELL_W / 2) * scale, (oy - top) * scale), label,
                      font=fnt, anchor="ms", fill=(250, 250, 250), stroke_width=2, stroke_fill=(24, 32, 41))
    for label, colour, points in marks:
        first = None
        for (x, y) in points:
            cell = cells.get((x, y))
            level = cell["level"] if cell else 0
            ox, oy = iso_origin(x, y, level)
            ox = (ox - left) * scale
            oy = (oy - top) * scale
            w, h = CELL_W * scale, CELL_H * scale
            poly = [(ox + w / 2, oy), (ox + w, oy + h / 2), (ox + w / 2, oy + h), (ox, oy + h / 2)]
            draw.polygon(poly, fill=colour + (70,), outline=colour + (255,))
            draw.line(poly + [poly[0]], fill=colour + (255,), width=max(2, int(2 * scale)))
            if first is None:
                first = (ox + w / 2, oy)
        if first is not None:
            draw.text((first[0] - 10 * scale, first[1] - 14 * scale), label,
                      font=fnt, fill=colour + (255,))
    radius = max(16, round(CELL_H * scale * 0.78))
    stroke = max(4, round(3 * scale))
    rings = []
    for x, y in audit_points:
        ox, oy = iso_origin(x, y, cells[x, y]["level"])
        cx = round((ox - left + CELL_W / 2) * scale)
        cy = round((oy - top + CELL_H / 2) * scale)
        rings.append((cx - radius, cy - radius, cx + radius, cy + radius))
    for ring in rings:
        draw.ellipse(ring, outline=(22, 15, 17, 255), width=stroke + 4)
    for ring in rings:
        red_ring = (ring[0] + 2, ring[1] + 2, ring[2] - 2, ring[3] - 2)
        draw.ellipse(red_ring, outline=(255, 63, 79, 255), width=stroke)
    for run in cliff_direction_runs:
        # The audit exports half-cell XY coordinates. The wall and actual
        # tread are compared on the same plane, two levels above the foot.
        def point(half_cell):
            x, y = half_cell
            ox, oy = iso_origin(x / 2, y / 2, run["datum"] + 2)
            return ((ox - left + CELL_W / 2) * scale, (oy - top + CELL_H / 2) * scale)

        segments = [(point(step["from"]), point(step["to"]),
                     (74, 231, 255, 255) if step["ramp"] else (255, 195, 64, 255))
                    for step in run["half_cell_steps"]]
        for start, end, _ in segments:
            draw.line((start, end), fill=(14, 20, 23, 255), width=stroke + 6)
        for start, end, colour in segments:
            draw.line((start, end), fill=colour, width=stroke)
        for x, y in (segments[0][0], segments[-1][1]):
            dot = max(5, stroke)
            draw.ellipse((x-dot, y-dot, x+dot, y+dot), fill=(255, 255, 255), outline=(14, 20, 23), width=2)
    return Image.alpha_composite(image.convert("RGBA"), overlay).convert("RGB")


def render_art(frame, cells, _title, max_width, max_height, missing, crop=None, marks=None,
               audit_points=(), starting_areas=(), show_resources=False, *, frame_mode=True,
               bounds=None, cliff_direction_runs=(), path_plan=None):
    # `_title` is deliberately unused: the picture is the map alone, without a
    # caption bar. The seed and settings are shown by whoever displays it.
    layers = []
    decks = []
    skipped = 0
    for (x, y), cell in sorted(cells.items(), key=sort_key):
        try:
            pieces = frame.pieces(cell["tile"], cell["sub"], cell["level"], cell["ramp"])
        except FileNotFoundError:
            skipped += 1
            missing.add(f"tile={cell['tile']} sub={cell['sub']}")
            continue
        ox, oy = iso_origin(x, y, cell["level"])
        for picture, mask, dx, dy in pieces:
            layers.append((picture, mask, ox + dx, oy + dy))
        overlay = cell["overlay"]
        if frame_mode and overlay in (100, 101, 231, 232):
            continue
        if overlay in (24, 25, 237, 238) or 74 <= overlay <= 101 or 205 <= overlay <= 232:
            try:
                deck = frame.bridge_overlay_frame(overlay, cell["overlay_data"])
            except FileNotFoundError as error:
                if not 74 <= overlay <= 101:
                    missing.add(Path(error.filename).name)
            except ValueError as error:
                missing.add(str(error))
            else:
                if deck:
                    picture, mask, dx, dy = deck
                    decks.append((picture, mask, ox + dx, oy + dy))
    if not layers:
        raise SystemExit("no TMP layers could be rendered (all assets missing?)")
    layers.extend(decks)
    if bounds is None:
        left = min(item[2] for item in layers)
        top = min(item[3] for item in layers)
        right = max(item[2] + item[0].width for item in layers)
        bottom = max(item[3] + item[0].height for item in layers)
    else:
        left, top, right, bottom = bounds
    image = Image.new("RGB", (max(1, right - left), max(1, bottom - top)), (28, 34, 38))
    for picture, mask, px, py in layers:
        image.paste(picture, (px - left, py - top), mask)
    base_width = image.width
    if crop is not None:
        image = image.resize((image.width * 2, image.height * 2), Image.LANCZOS)
    else:
        image = fit(image, max_width, max_height)
    image = draw_marks(image, cells, left, top, base_width, marks or (), audit_points, starting_areas, show_resources,
                       cliff_direction_runs, path_plan)
    return image, skipped


def draw_cell(draw, x, y, color, level=0, outline=None, width=0, offset=(0, 0)):
    cx, cy = iso_origin(x, y, level)
    cx -= offset[0]
    cy -= offset[1]
    points = [(cx + CELL_W // 2, cy), (cx + CELL_W, cy + CELL_H // 2),
              (cx + CELL_W // 2, cy + CELL_H), (cx, cy + CELL_H // 2)]
    draw.polygon(points, fill=color, outline=outline, width=width)


def diagram_bounds(cells):
    """Pixel box of the flat (level-0) diamond diagram."""
    diffs = [x - y for x, y in cells]
    sums = [x + y for x, y in cells]
    left = min(diffs) * (CELL_W // 2)
    right = max(diffs) * (CELL_W // 2) + CELL_W
    top = min(sums) * (CELL_H // 2)
    bottom = max(sums) * (CELL_H // 2) + CELL_H
    return left, top, right, bottom


def render_structure(cells, categories, title, max_width, max_height, crop=None):
    left, top, right, bottom = diagram_bounds(cells)
    image = Image.new("RGB", (max(1, right - left), max(1, bottom - top)), (24, 28, 32))
    draw = ImageDraw.Draw(image)
    counts = {}
    offset = (left, top)
    for (x, y), cell in sorted(cells.items(), key=sort_key):
        category, _ = classify(cell["tile"], categories)
        counts[category] = counts.get(category, 0) + 1
        draw_cell(draw, x, y, CATEGORY_COLORS.get(category, (90, 90, 90)), offset=offset)
        # Water marking: a small blue-ish notch is unnecessary for water (it is
        # already blue); outline waterfall / water-cliff cells so they pop.
        if category in ("waterfall", "water_cliff"):
            draw_cell(draw, x, y, None, outline=(255, 255, 255), width=1, offset=offset)
    image = draw_legend(image, counts, title)
    if crop is not None:
        image = image.resize((image.width * 2, image.height * 2), Image.LANCZOS)
    else:
        image = fit(image, max_width, max_height)
    return image, counts


LEVEL_COLORS = [
    (38, 70, 83), (42, 157, 143), (138, 201, 38), (255, 183, 3),
    (251, 133, 0), (233, 80, 43), (215, 38, 61), (166, 30, 77),
    (114, 17, 74), (76, 12, 66), (48, 70, 120), (33, 45, 90), (18, 18, 46),
]


def render_levels(cells, title, base_level, max_width, max_height, crop=None):
    left, top, right, bottom = diagram_bounds(cells)
    image = Image.new("RGB", (max(1, right - left), max(1, bottom - top)), (14, 14, 18))
    draw = ImageDraw.Draw(image)
    counts = {}
    for (x, y), cell in sorted(cells.items(), key=sort_key):
        level = max(0, min(len(LEVEL_COLORS) - 1, cell["level"]))
        counts[level] = counts.get(level, 0) + 1
        draw_cell(draw, x, y, LEVEL_COLORS[level])
    # Water overlay: cell is ordinary water if the tile looks like the water set.
    water_cells = [key for key, cell in cells.items() if cell.get("_water")]
    for x, y in water_cells:
        level = max(0, min(len(LEVEL_COLORS) - 1, cells[(x, y)]["level"]))
        cx, cy = iso_origin(x, y, 0)
        points = [(cx + CELL_W // 2, cy), (cx + CELL_W, cy + CELL_H // 2),
                  (cx + CELL_W // 2, cy + CELL_H), (cx, cy + CELL_H // 2)]
        draw.polygon(points, fill=(70, 150, 220), outline=(210, 235, 255))
    image = draw_legend(image, counts, title, level_scale=True)
    if crop is not None:
        image = image.resize((image.width * 2, image.height * 2), Image.LANCZOS)
    else:
        image = fit(image, max_width, max_height)
    return image, counts


def draw_legend(image, counts, title, level_scale=False):
    """Bake a small legend onto the right/bottom of the diagram."""
    entries = list(CATEGORY_LABELS.items()) if not level_scale else \
        [(f"Level {i}", None) for i in range(len(LEVEL_COLORS))]
    legend_width = 230
    canvas = Image.new("RGB", (image.width + legend_width, image.height), (20, 24, 28))
    canvas.paste(image, (0, 0))
    draw = ImageDraw.Draw(canvas)
    draw.text((image.width + 14, 12), title[:34], font=font(17), fill=(235, 235, 235))
    y = 46
    if level_scale:
        for level, color in enumerate(LEVEL_COLORS):
            draw.rectangle((image.width + 16, y, image.width + 40, y + 16), fill=color)
            draw.text((image.width + 50, y), f"L{level:02d}  {counts.get(level, 0)}",
                      font=font(13), fill=(225, 225, 225))
            y += 21
        y += 6
        draw.rectangle((image.width + 16, y, image.width + 40, y + 16), fill=(70, 150, 220),
                       outline=(210, 235, 255))
        draw.text((image.width + 50, y), "water cell", font=font(13), fill=(225, 225, 225))
    else:
        for key, label in CATEGORY_LABELS.items():
            color = CATEGORY_COLORS[key]
            draw.rectangle((image.width + 16, y, image.width + 40, y + 16), fill=color)
            draw.text((image.width + 50, y), f"{label}  {counts.get(key, 0)}",
                      font=font(13), fill=(225, 225, 225))
            y += 21
    return canvas


def main(argv=None):
    """Render one .state file. `argv` defaults to the command line so the same
    function serves the CLI and the window's in-process call."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("state", type=Path, help=".state dump written by PreviewMaps.exe")
    parser.add_argument("--png", type=Path, default=None, help="main PNG path")
    parser.add_argument("--crop", type=str, default=None, help="x,y,r local zoom")
    parser.add_argument("--title", default=None, help="title text")
    parser.add_argument("--max-width", type=int, default=3000)
    parser.add_argument("--max-height", type=int, default=2000)
    parser.add_argument("--no-analysis", action="store_true", help="skip structure/levels diagrams")
    parser.add_argument("--show-debug-markers", action="store_true",
                        help="overlay object/structure/ore/spawn debug diamonds (off by default)")
    parser.add_argument("--show-start-areas", action="store_true",
                        help="outline the reserved starting areas and highlight ore and gems across the map")
    parser.add_argument("--classification", type=Path, default=None,
                        help="classification report path (default depends on --mode)")
    parser.add_argument("--path-plan", type=Path, help="stage directory containing planned-path-*.tsv")
    parser.add_argument("--mark", action="append", default=[],
                        help="LABEL:RRGGBB:x1,y1;x2,y2 ... annotate cells on the real art")
    parser.add_argument("--cliff-direction-runs", type=Path, help="draw the measured segments from CheckTerrain.py's JSON")
    parser.add_argument("--cliff-direction-at", type=str, help="select one measured run by its x,y audit coordinate")
    parser.add_argument("--mode", choices=("framework", "normal"), default="framework",
                        help="framework art (fa2extra overlay + NewMarbleMadness + HeightBase/"
                             "MMRampBase, default) or the ordinary theatre art (normal)")
    args = parser.parse_args(argv)
    cliff_runs = []
    if args.cliff_direction_runs:
        cliff_runs = json.loads(args.cliff_direction_runs.read_text(encoding="utf-8"))
        if args.cliff_direction_at:
            try:
                x, y = map(int, args.cliff_direction_at.split(","))
            except ValueError:
                parser.error("--cliff-direction-at expects x,y")
            cliff_runs = [run for run in cliff_runs if run["at"] == [x, y]]
            if not cliff_runs:
                parser.error("no measured cliff run at that coordinate")
    elif args.cliff_direction_at:
        parser.error("--cliff-direction-at requires --cliff-direction-runs")

    state = args.state.resolve()
    width, height, base, cells = read_state(state)
    info = {}
    json_path = state.with_suffix(".json")
    if json_path.exists():
        try:
            info = json.loads(json_path.read_text(encoding="utf-8"))
        except json.JSONDecodeError:
            info = {}

    theater = str(info.get("params", {}).get("theater", "temperate")).lower()
    if args.mode == "normal":
        frame = PlainTheater(theater)
    else:
        frame = load_framework()
    json_families = families_from_json(info)
    ini_families = families_from_ini(frame)
    families = merge_families(json_families, ini_families)
    for family in families:
        family.pop("_source", None)

    # A cell is "water" when it is an ordinary water-set tile (W/ sub 0).
    for cell in cells.values():
        cell["_water"] = False
    water_ranges = [(f["base"], f["count"]) for f in families
                    if f["category"] == "water"]
    for cell in cells.values():
        for water_base, water_count in water_ranges:
            if water_base >= 0 and water_count > 0 and water_base <= cell["tile"] < water_base + water_count:
                cell["_water"] = True
                break

    crop = None
    crop_tag = ""
    if args.crop:
        try:
            cx, cy, radius = [int(v) for v in args.crop.split(",")]
        except ValueError as exc:
            raise SystemExit("--crop expects x,y,r") from exc
        crop = (cx, cy, radius)
        crop_tag = f" | crop ({cx},{cy}) r={radius}"
        cells = {key: value for key, value in cells.items()
                 if abs(key[0] - cx) <= radius and abs(key[1] - cy) <= radius}
        if not cells:
            raise SystemExit(f"crop ({cx},{cy},{radius}) contains no cells")

    # T6 terrain-object overlay: the TMP art cannot show editor objects, so
    # draw their footprint diamonds on top of the real-tile render.
    object_points = []
    objects_path = Path(str(state) + ".objects")
    if objects_path.exists():
        for line in objects_path.read_text(errors="replace").splitlines():
            parts = line.split()
            if len(parts) >= 2:
                try:
                    object_points.append((int(parts[0]), int(parts[1])))
                except ValueError:
                    pass
        if crop is not None:
            object_points = [p for p in object_points
                             if abs(p[0] - crop[0]) <= crop[2]
                             and abs(p[1] - crop[1]) <= crop[2]]

    bridge_points = [(x, y) for (x, y), cell in cells.items()
                     if cell.get("overlay", -1) == 92]
    ore_points = [(x, y) for (x, y), cell in cells.items()
                  if 102 <= cell.get("overlay", -1) <= 121]
    spawn_points = []
    spawns_path = Path(str(state) + ".spawns")
    if spawns_path.exists():
        for line in spawns_path.read_text(errors="replace").splitlines():
            parts = line.split()
            if len(parts) >= 2:
                try:
                    spawn_points.append((int(parts[0]), int(parts[1])))
                except ValueError:
                    pass
        if crop is not None:
            spawn_points = [p for p in spawn_points
                            if abs(p[0] - crop[0]) <= crop[2]
                            and abs(p[1] - crop[1]) <= crop[2]]

    structure_points = []
    structures_path = Path(str(state) + ".structures")
    if structures_path.exists():
        for line in structures_path.read_text(errors="replace").splitlines():
            parts = line.split()
            if len(parts) >= 2:
                try:
                    structure_points.append((int(parts[0]), int(parts[1])))
                except ValueError:
                    pass
        if crop is not None:
            structure_points = [p for p in structure_points
                                if abs(p[0] - crop[0]) <= crop[2]
                                and abs(p[1] - crop[1]) <= crop[2]]

    marks = []
    if args.show_debug_markers:
        if spawn_points:
            marks.append(("spawns", (200, 90, 235), spawn_points))
        if bridge_points:
            marks.append(("bridge", (185, 135, 80), bridge_points))
        if ore_points:
            marks.append(("ore", (235, 200, 80), ore_points))
        if structure_points:
            marks.append(("structures", (90, 150, 235), structure_points))
        if object_points:
            marks.append(("objects", (90, 210, 130), object_points))
    for spec in args.mark:
        try:
            label_part, colour_part, points_part = spec.split(":", 2)
            colour = tuple(int(colour_part[i:i + 2], 16) for i in (0, 2, 4))
            points = []
            for chunk in points_part.split(";"):
                cx_, cy_ = (int(v) for v in chunk.split(","))
                points.append((cx_, cy_))
            marks.append((label_part, colour, points))
        except ValueError:
            raise SystemExit(f"--mark expects LABEL:RRGGBB:x,y;x,y (got {spec!r})")

    mode = args.mode
    label = info.get("label") or state.stem
    suffix = "-normal" if mode == "normal" else ""
    png = args.png or state.with_name(f"{state.stem}{suffix}.png")
    png.parent.mkdir(parents=True, exist_ok=True)
    rejection_points = read_rejection_points(state)
    audit_points = sorted(cells.keys() & (rejection_points or ()))
    title = args.title or (
        f"{label} | {width}x{height} | water {info.get('params', {}).get('water', '?')} "
        f"| cliffs {info.get('params', {}).get('cliffs', '?')}"
        f" | seed {info.get('seed_user', '?')}"
        f" | objects {len(object_points)} | structures {len(structure_points)}"
        f" | ore {len(ore_points)} | spawns {len(spawn_points)}"
        f" | bridges {len(bridge_points)}{crop_tag} | {mode}")
    if rejection_points is not None:
        title += f"  |  {len(rejection_points)} hard errors"

    missing = set()
    art, skipped = render_art(frame, cells, title, args.max_width, args.max_height,
                              missing, crop, marks=marks, audit_points=audit_points,
                              starting_areas=info.get("starting_areas", ()) if args.show_start_areas else (),
                              show_resources=args.show_start_areas, frame_mode=args.mode == "framework",
                              cliff_direction_runs=cliff_runs, path_plan=args.path_plan)
    art.save(png)
    print(f"art       {png}  ({art.width}x{art.height}, {len(cells)} cells, {skipped} cells without TMP)")

    counts = {}
    if not args.no_analysis:
        structure_name = png.with_name(png.stem + "-structure.png")
        levels_name = png.with_name(png.stem + "-levels.png")
        categories_for_cell = families
        structure, counts = render_structure(cells, categories_for_cell, title,
                                             args.max_width, args.max_height, crop)
        structure.save(structure_name)
        levels, _ = render_levels(cells, title, base, args.max_width, args.max_height, crop)
        levels.save(levels_name)
        print(f"structure {structure_name}")
        print(f"levels    {levels_name}")

    missing.update(frame.missing)
    report = {
        "state": str(state),
        "png": str(png),
        "mode": mode,
        "theater": theater,
        "tile_source": str(frame.folder) if mode == "normal" else "Release/fa2extra.mix",
        "width": width,
        "height": height,
        "base_level": base,
        "cells": len(cells),
        "families": families,
        "category_colors": {key: list(value) for key, value in CATEGORY_COLORS.items()},
        "category_counts": counts,
        "missing_assets": sorted(missing),
        "tiles_without_tmp": skipped,
    }
    if rejection_points is not None:
        report["hard_errors"] = len(rejection_points)
        report["marked_hard_error_cells"] = audit_points
    classification = args.classification or HARNESS_OUTPUT / (
        "preview_render_classification-normal.json" if mode == "normal"
        else "preview_render_classification.json")
    classification.parent.mkdir(parents=True, exist_ok=True)
    classification.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"classify  {classification}")
    if missing:
        print(f"missing assets ({len(missing)}): " + ", ".join(sorted(missing)[:12]) +
              (" ..." if len(missing) > 12 else ""))
    else:
        print("missing assets: none")


if __name__ == "__main__":
    sys.exit(main())
