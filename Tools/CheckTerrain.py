"""Read .map/.yrm or a frozen terrain .txt; run the shared native checker.

The decoder only imports map cells. All connection and repair decisions are
made by the same C++ module used by FA2sp.dll. Original map files are read-only.
"""
from pathlib import Path
import argparse
import base64
import configparser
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


def map_cells(path, *, include_bridge_repair_huts=False):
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
    overlay = {}
    if ini.has_section('OverlayPack') and ini.has_section('OverlayDataPack'):
        types, frames = overlays(ini, 'OverlayPack'), overlays(ini, 'OverlayDataPack')
        for index, value in enumerate(types):
            if value != 255:
                at = index % 512, index // 512
                overlay[at] = value, frames[index]
                cells.setdefault(at, (0, 0, 0))
    lines = [f"{width} {height} 0"]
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
    parser.add_argument("--ini-dir", type=Path)
    parser.add_argument("--tile-dir", type=Path)
    parser.add_argument("--ramp-dir", type=Path, default=root / "Release/Resources/HighPriority")
    args = parser.parse_args()
    exe = root / "MapGenerator/Release/Tests/TerrainConnectionCheck.exe"
    if not exe.exists():
        parser.error("Run MapGenerator/Tools/BuildConnectionCheck.ps1 first")
    ini_dir = args.ini_dir or next(p for p in (root / "MapGenerator").iterdir() if (p / "temperatmd.ini").exists())
    theater, text = (map_cells(args.map, include_bridge_repair_huts=True) if args.map.suffix.lower() in (".map", ".yrm", ".mpr")
                     else (args.theater == "snow", args.map.read_text(encoding="utf-8-sig")))
    tile_dir = args.tile_dir or root / "Release/MapGenerator-master/Tile资源" / ("雪地" if theater else "温和")
    if args.report.resolve() == args.map.resolve() or (args.repair_snapshot and args.repair_snapshot.resolve() in (args.map.resolve(), args.report.resolve())):
        parser.error("Input, report and repaired snapshot must use different paths")
    args.report.parent.mkdir(parents=True, exist_ok=True)
    if args.repair_snapshot:
        args.repair_snapshot.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="rmg-connection-") as temp:
        snapshot = Path(temp) / "terrain.txt"
        snapshot.write_text(text, encoding="utf-8")
        command = [exe, ini_dir, tile_dir, args.ramp_dir, str(int(theater)), snapshot, args.report]
        if args.repair_snapshot:
            command.append(args.repair_snapshot)
        return subprocess.run(list(map(str, command)), check=False).returncode


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError, configparser.Error, StopIteration) as error:
        print(f"terrain-check: {error}", file=sys.stderr)
        raise SystemExit(2)
