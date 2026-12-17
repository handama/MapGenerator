"""Read .map/.yrm or a frozen terrain .txt; run the shared native checker.

The decoder only imports map cells. All connection and repair decisions are
made by the same C++ module used by FA2sp.dll. Original map files are read-only.
"""
from pathlib import Path
import argparse
import base64
import configparser
import csv
import json
import struct
import subprocess
import sys
import tempfile


def lzo1x(data, expected):
    """Bounds-checked LZO1X block decoder (M1/M2/M3/M4, including overlap)."""
    pos, out = 0, bytearray()

    def read():
        nonlocal pos
        if pos >= len(data):
            raise ValueError("truncated LZO block")
        value = data[pos]
        pos += 1
        return value

    def literals(n):
        nonlocal pos
        if pos + n > len(data) or len(out) + n > expected:
            raise ValueError("LZO literal overrun")
        out.extend(data[pos:pos + n])
        pos += n

    def copy(distance, n):
        if distance <= 0 or distance > len(out) or len(out) + n > expected:
            raise ValueError("invalid LZO back reference")
        for _ in range(n):
            out.append(out[-distance])

    def extended(value):
        while True:
            byte = read()
            if byte:
                return value + byte
            value += 255

    first = read()
    if first > 17:
        n = first - 17
        literals(n)
        token = read()
        state = "match" if n < 4 else "first"
    else:
        pos = 0
        state, token = "main", 0
    while True:
        if state == "main":
            token = read()
            if token < 16:
                n = token if token else extended(15)
                literals(n + 3)
                token = read()
                state = "first"
            else:
                state = "match"
        if state == "first":
            if token < 16:
                copy(1 + 0x800 + (token >> 2) + (read() << 2), 3)
                state = "done"
            else:
                state = "match"
        if state == "match":
            if token < 16:
                copy(1 + (token >> 2) + (read() << 2), 2)
            elif token >= 64:
                copy(1 + ((token >> 2) & 7) + (read() << 3), (token >> 5) + 1)
            elif token >= 32:
                n = token & 31
                n = n if n else extended(31)
                copy(1 + (read() >> 2) + (read() << 6), n + 2)
            else:
                high = (token & 8) << 11
                n = token & 7
                n = n if n else extended(7)
                distance = high + (read() >> 2) + (read() << 6)
                if not distance:
                    if n != 1 or pos != len(data) or len(out) != expected:
                        raise ValueError("invalid LZO end marker or size")
                    return bytes(out)
                copy(distance + 0x4000, n + 2)
            state = "done"
        if state == "done":
            n = data[pos - 2] & 3
            if n:
                literals(n)
                token, state = read(), "match"
            else:
                state = "main"


def lcw(data):
    """Decode one bounded Westwood Format 80 overlay block."""
    out, pos = bytearray(), 0

    def word():
        nonlocal pos
        if pos + 2 > len(data):
            raise ValueError('Truncated overlay word')
        value = struct.unpack_from('<H', data, pos)[0]
        pos += 2
        return value

    def copy(offset, count):
        if offset < 0 or offset >= len(out):
            raise ValueError('Invalid overlay back reference')
        for i in range(count):
            out.append(out[offset + i])

    while pos < len(data):
        code = data[pos]
        pos += 1
        if code == 128:
            return bytes(out)
        if code < 128:
            if pos == len(data):
                raise ValueError('Truncated overlay reference')
            offset = len(out) - (((code & 15) << 8) + data[pos])
            pos += 1
            copy(offset, (code >> 4) + 3)
        elif code < 192:
            count = code & 63
            if pos + count > len(data):
                raise ValueError('Truncated overlay literal')
            out.extend(data[pos:pos + count])
            pos += count
        elif code == 254:
            count = word()
            if pos == len(data):
                raise ValueError('Truncated overlay fill')
            out.extend(bytes([data[pos]]) * count)
            pos += 1
        else:
            count = word() if code == 255 else (code & 63) + 3
            copy(word(), count)
        if len(out) > 8192:
            raise ValueError('Overlay block exceeds 8192 bytes')
    raise ValueError('Missing LCW end marker')


def overlays(ini, section):
    data = base64.b64decode(''.join(ini[section][k] for k in sorted(ini[section], key=int)), validate=True)
    out, pos = bytearray(), 0
    while pos < len(data):
        if pos + 4 > len(data):
            raise ValueError('Truncated overlay block header')
        count, expected = struct.unpack_from('<HH', data, pos)
        pos += 4
        block = lcw(data[pos:pos + count])
        if len(block) != expected:
            raise ValueError('Incorrect overlay block size')
        out.extend(block)
        pos += count
    if len(out) != 512 * 512:
        raise ValueError('Incorrect overlay plane size')
    return out


def verified_dry_contacts(directory, cells):
    """Only a committed return and both actual native subcells can attest a missing apron."""
    log, frames = directory / "paving-local-exchanges.tsv", directory / "paving-owners.tsv"
    if not log.is_file() or not frames.is_file():
        return set()

    def rows(file):
        with file.open(encoding="utf-8-sig", newline="") as source:
            yield from csv.DictReader(source, delimiter="\t")

    pending = {}
    evidence = []
    try:
        for edit in rows(log):
            if edit["committed"] != "1":
                continue
            active, neighbor = edit["active"], edit["neighbor"]
            depth, count, limit = (int(edit[k]) for k in ("depth", "ordinary", "limit"))
            key = active, neighbor, depth, limit
            if not 1 <= depth <= 5 or not 0 < count <= min(limit, int(edit["withdrawn"])):
                return set()
            if edit["outcome"] == "withdrawing":
                if limit != max(15, 3 * count):
                    return set()
                pending[key] = pending.get(key, 0) + 1
            elif edit["outcome"] == "reconnected":
                if not pending.get(key) or int(edit["restored"]) <= 0 or int(edit["projected-edges"]) <= 0:
                    return set()
                pending[key] -= 1
                for contact in edit.get("dry-contacts", "").split():
                    x, y, a, b = map(int, contact.split(","))
                    evidence.append(((x, y), (a, b), {active, neighbor}))
            if sum(pending.values()) != int(edit["pending"]):
                return set()
        if not evidence or any(pending.values()):
            return set()
        actual = {}
        for r in rows(frames):
            p = int(r["x"]), int(r["y"])
            if p in cells and cells[p][:2] == (int(r["tile"]), int(r["subTile"])):
                actual[p] = r["structure"], r["contour"]
        return {(bank, face) for bank, face, owners in evidence
                if bank in actual and face in actual and actual[bank][0] == "shore"
                and actual[face][0] == "cliff" and {actual[bank][1], actual[face][1]} == owners
                and abs(bank[0] - face[0]) + abs(bank[1] - face[1]) == 1
                and cells[bank][2] == cells[face][2]}
    except (OSError, KeyError, ValueError, TypeError, csv.Error):
        return set()


def map_cells(path, *, include_bridge_repair_huts=False, apron_contacts=None):
    ini = configparser.ConfigParser(interpolation=None, strict=False)
    ini.read_string(path.read_bytes().decode("utf-8-sig", errors="replace"))
    _, _, width, height = map(int, ini["Map"]["Size"].split(","))
    theater = 1 if ini["Map"].get("Theater", "TEMPERATE").upper() == "SNOW" else 0
    if ini["Map"].get("Theater", "TEMPERATE").upper() not in ("SNOW", "TEMPERATE"):
        raise ValueError("Only TEMPERATE and SNOW rules are supported")
    if not 1 <= width <= 256 or not 1 <= height <= 256:
        raise ValueError("invalid map dimensions")
    section = ini["IsoMapPack5"]
    packed = base64.b64decode("".join(section[key].strip() for key in sorted(section, key=int)), validate=True)
    unpacked, pos = bytearray(), 0
    limit = (width + height + 1) ** 2 * 11
    while pos < len(packed):
        if pos + 4 > len(packed):
            raise ValueError("truncated IsoMapPack5 header")
        compressed, expected = struct.unpack_from("<HH", packed, pos)
        pos += 4
        if not compressed or pos + compressed > len(packed) or len(unpacked) + expected > limit:
            raise ValueError("invalid IsoMapPack5 segment")
        unpacked.extend(lzo1x(packed[pos:pos + compressed], expected))
        pos += compressed
    if len(unpacked) % 11:
        raise ValueError("incomplete IsoMapPack5 record")
    cells = {}
    for x, y, tile, sub, level, ice in struct.iter_unpack("<HHIBBB", unpacked):
        if x == y == 0:
            continue
        # 0xFFFF/0xFFFFFFFF denotes clear ground. Duplicate filler records may
        # occur outside the playable diamond, but actual cells must be unique.
        if (x, y) in cells:
            raise ValueError(f"duplicate map cell ({x},{y})")
        cells[x, y] = (0 if tile in (0xFFFF, 0xFFFFFFFF) else tile, sub, level)
    if apron_contacts is not None:
        apron_contacts.update(verified_dry_contacts(path.parent, cells))
    overlay = {}
    if ini.has_section('OverlayPack') and ini.has_section('OverlayDataPack'):
        types, frames = overlays(ini, 'OverlayPack'), overlays(ini, 'OverlayDataPack')
        for index, value in enumerate(types):
            if value != 255:
                at = index % 512, index // 512
                overlay[at] = value, frames[index]
                cells.setdefault(at, (0, 0, 0))
    lines = [f"{width} {height} 0"]
    if ini.has_option("Map", "LocalSize"):
        local = tuple(map(int, ini["Map"]["LocalSize"].split(",")))
        if len(local) != 4:
            raise ValueError("invalid LocalSize rectangle")
        if min(local[2:]) > 0:
            lines.append("# local-size " + " ".join(map(str, local)))
    for (x, y), (t, s, z) in sorted(cells.items()):
        line = f"{x} {y} {t} {s} {z} -1"
        if overlay:
            kind, data = overlay.get((x, y), (-1, 0))
            line += f" 0 0 {kind} {data}"
        lines.append(line)
    if include_bridge_repair_huts:
        # The generator records player anchors even in single-player exports.
        # Older multiplayer maps use only the ordinary numbered waypoints.
        if ini.has_section("MapGeneratorPlayerRegions"):
            for key, value in ini["MapGeneratorPlayerRegions"].items():
                if key.startswith("start") and key[5:].isdigit():
                    x, y, *_ = map(int, value.split(","))
                    lines.append(f"# starting-point {x} {y}")
        elif ini.has_section("Waypoints"):
            players = ini.getint("Header", "NumberStartingPoints", fallback=0)
            if not players and ini.getboolean("Basic", "MultiplayerOnly", fallback=False):
                players = 8
            for player in range(min(players, 8)):
                value = ini.getint("Waypoints", str(player), fallback=None)
                if value is not None:
                    y, x = divmod(value, 1000)
                    lines.append(f"# starting-point {x} {y}")
        structures = ini["Structures"].values() if ini.has_section("Structures") else ()
        for value in structures:
            fields = [field.strip() for field in value.split(",")]
            if len(fields) < 5:
                raise ValueError("invalid structure record")
            # Structure fields 3 and 4 use the same order as IsoMapPack5.
            x, y = int(fields[3]), int(fields[4])
            if fields[1].upper() == "CABHUT":
                lines.append(f"# bridge-repair-hut {x} {y}")
            else:
                lines.append(f"# building {x} {y} {fields[1]}")
        if ini.has_section("Terrain"):
            for index in ini["Terrain"]:
                y, x = divmod(int(index), 1000)
                lines.append(f"# wheel-obstacle {x} {y}")
    return theater, "\n".join(lines) + "\n"


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--theater", choices=("temperate", "snow"), default="temperate", help="for TXT inputs")
    parser.add_argument("--repair-snapshot", type=Path, help="write a repaired TXT copy; never modify the map")
    parser.add_argument("--contour-fit", action="store_true",
                        help="review long lines/arcs (40+), compound turns and native repetitions; also retain 10..30-cell observations")
    parser.add_argument("--contour-min-score", type=float, default=None, metavar="0..100",
                        help="include representative geometric matches at or above this score (default 80)")
    parser.add_argument("--contour-preview", type=Path, metavar="PNG",
                        help="draw examples from the report, including fitted models and native traces")
    parser.add_argument("--cliff-direction-runs", type=Path, metavar="JSON",
                        help="export hard-limit cliff runs with the native wall and ramp owner of each step")
    parser.add_argument("--compare-contour-state", type=Path, metavar="EARLIER.state",
                        help="measure which edges of each final fit were already present in an earlier state of the same run")
    parser.add_argument("--ini-dir", type=Path)
    parser.add_argument("--tile-dir", type=Path)
    parser.add_argument("--ramp-dir", type=Path, default=root / "Release/Resources/HighPriority")
    parser.add_argument("--highway-network", type=Path, metavar="JSON",
                        help="report paved components, caps and default vehicle groups inside LocalSize")
    parser.add_argument("--starting-routes", type=Path, metavar="JSON",
                        help="measure each player's wheel-accessible ground before and after applying LocalSize")
    args = parser.parse_args()
    exe = root / "MapGenerator/Release/Tests/TerrainConnectionCheck.exe"
    if not exe.exists():
        parser.error("Run MapGenerator/Tools/BuildConnectionCheck.ps1 first")
    ini_dir = args.ini_dir or next(p for p in (root / "MapGenerator").iterdir() if (p / "temperatmd.ini").exists())
    aprons = set()
    theater, text = (map_cells(args.map, include_bridge_repair_huts=True, apron_contacts=aprons) if args.map.suffix.lower() in (".map", ".yrm", ".mpr")
                     else (args.theater == "snow", args.map.read_text(encoding="utf-8-sig")))
    tile_dir = args.tile_dir or root / "Release/MapGenerator-master/Tile资源" / ("雪地" if theater else "温和")
    files = [p.resolve() for p in (args.map, args.report, args.repair_snapshot, args.contour_preview, args.cliff_direction_runs,
                                  args.compare_contour_state, args.starting_routes, args.highway_network) if p]
    if len(set(files)) != len(files):
        parser.error("Input and each output must use different paths")
    if args.contour_min_score is not None and not 0 <= args.contour_min_score <= 100:
        parser.error("Contour score must be between 0 and 100")
    if args.compare_contour_state and any(p.suffix.lower() not in (".state", ".txt") for p in (args.map,args.compare_contour_state)):
        parser.error("Use two native state snapshots; they record the datum before and after the map-wide height shift")
    args.report.parent.mkdir(parents=True, exist_ok=True)
    if args.repair_snapshot:
        args.repair_snapshot.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="rmg-connection-") as temp:
        snapshot = Path(temp) / "terrain.txt"
        snapshot.write_text(text, encoding="utf-8")
        command = [exe, ini_dir, tile_dir, args.ramp_dir, str(int(theater)), snapshot, args.report]
        if aprons:
            evidence = Path(temp) / "dry-contacts.txt"
            evidence.write_text("".join(f"{x} {y} {a} {b}\n" for (x, y), (a, b) in sorted(aprons)), encoding="ascii")
            command[1:1] = ["--dry-apron-contacts", evidence]
        if args.starting_routes:
            args.starting_routes.parent.mkdir(parents=True, exist_ok=True)
            command[1:1] = ["--starting-routes", args.starting_routes]
        if args.highway_network:
            args.highway_network.parent.mkdir(parents=True, exist_ok=True)
            command[1:1] = ["--highway-network", args.highway_network]
        if args.cliff_direction_runs:
            args.cliff_direction_runs.parent.mkdir(parents=True, exist_ok=True)
            command[1:1] = ["--cliff-direction-runs", args.cliff_direction_runs]
        if args.repair_snapshot:
            command.append(args.repair_snapshot)
        fit = args.contour_fit or args.contour_min_score is not None or args.contour_preview is not None or args.compare_contour_state
        if fit:
            from ContourFits import DEFAULT_THRESHOLD, review
            paths_file = Path(temp) / "native-contours.json"
            command[1:1] = ["--contour-paths", paths_file]
        status = subprocess.run(list(map(str, command)), check=False).returncode
        if fit and not paths_file.exists():
            raise ValueError("Native contour export failed. Rebuild with MapGenerator/Tools/BuildConnectionCheck.ps1 and check the input.")
        if fit and status in (0, 1):
            paths = json.loads(paths_file.read_text(encoding="utf-8"))
            if any(p["kind"] == "cliff" and "ramp_spans" not in p for p in paths):
                raise ValueError("The native checker predates ramp contours. Run MapGenerator/Tools/BuildConnectionCheck.ps1.")
            result = review(paths, DEFAULT_THRESHOLD if args.contour_min_score is None else args.contour_min_score)
            if args.compare_contour_state:
                from ContourFits import compare_stage
                with args.compare_contour_state.open(encoding="utf-8-sig") as source:
                    prior_size = tuple(map(int, source.readline().split()))
                current_size = tuple(map(int, text.split("\n",1)[0].split()))
                if len(prior_size)!=3 or len(current_size)!=3 or prior_size[:2] != current_size[:2]:
                    raise ValueError("Contour comparison requires two state headers with matching map dimensions")
                earlier_file = Path(temp)/"prior-contours.json"
                earlier_report = Path(temp)/"prior-hard-audit.json"
                prior_command = [exe, "--contour-paths", earlier_file, ini_dir, tile_dir, args.ramp_dir,
                                 str(int(theater)), args.compare_contour_state, earlier_report]
                prior_status = subprocess.run(list(map(str, prior_command)), check=False).returncode
                if prior_status not in (0,1) or not earlier_file.exists():
                    raise ValueError("Could not export native paths for the earlier contour state")
                earlier = json.loads(earlier_file.read_text(encoding="utf-8"))
                result["compared_state"] = str(args.compare_contour_state)
                result["prior_geometry"] = compare_stage(earlier,paths,result["matches"],prior_size[2],current_size[2])
                result["prior_actionable_geometry"] = compare_stage(earlier,paths,result["actionable"],prior_size[2],current_size[2])
            report = json.loads(args.report.read_text(encoding="utf-8"))
            report["contour_fit"] = result
            args.report.write_text(json.dumps(report, ensure_ascii=False, separators=(",", ":"))+"\n", encoding="utf-8")
            if args.contour_preview:
                from ContourFits import preview
                label = args.map.parent.name if args.map.stem.lower() == "final" else args.map.stem
                preview(paths, result, args.contour_preview, label)
            ramp_hits = sum(bool(m["ramp_ids"]) for m in result["matches"])
            axis_hits = sum(bool(m["axis_kind"]) for m in result["matches"])
            print(f"Contour fits: {len(result['actionable'])} actionable sites, severity {result['actionable_total_severity']}; "
                  f"{len(result['matches'])} representative observations on {len(paths)} native chains; "
                  f"{len(result['ramps'])} ramp crossings, {ramp_hits} matches touch ramps; "
                  f"{axis_hits} exact map-axis observations")
        return status


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError, ImportError, configparser.Error, StopIteration) as error:
        print(f"terrain-check: {error}", file=sys.stderr)
        raise SystemExit(2)
