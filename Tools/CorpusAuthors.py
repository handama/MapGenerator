"""Match a read-only map corpus against MPMaps.ini and deduplicate terrain samples.

Example (the catalog's game directory is inferred from its INI/ directory):
  python CorpusAuthors.py --catalog GAME/INI/MPMaps.ini --out REPORT_DIR SNOW TEMPERATE
"""
import argparse
import base64
from collections import Counter, defaultdict
import configparser
import hashlib
import json
from pathlib import Path, PureWindowsPath
import re
import struct
import unicodedata

from CheckTerrain import lzo1x, overlays


FOCUS = {"gooey_106", "handama", "yugram"}
RECORD = struct.Struct("<HHIBBB")
SECTION = re.compile(rb"(?m)^[ \t]*\[([^\]\r\n]+)\][ \t]*\r?$")
PROOF_ORDER = ("file_sha256", "terrain_sha256", "name_size_waypoints",
               "embedded_basic_author", "unresolved")


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def decode(raw):
    for encoding in ("utf-8-sig", "gb18030"):
        try:
            return raw.decode(encoding).strip()
        except UnicodeDecodeError:
            pass
    return raw.decode("cp1252", errors="replace").strip()


def sections(raw, requested):
    """Only read the desired sections. User maps may contain unrelated mod INI."""
    result = defaultdict(dict)
    headers = list(SECTION.finditer(raw.removeprefix(b"\xef\xbb\xbf")))
    raw = raw.removeprefix(b"\xef\xbb\xbf")
    for i, header in enumerate(headers):
        name = header.group(1).lower()
        if name not in requested:
            continue
        end = headers[i + 1].start() if i + 1 < len(headers) else len(raw)
        for line in raw[header.end():end].splitlines():
            key, sep, val = line.partition(b"=")
            if sep and key.strip() and not key.lstrip().startswith(b";"):
                result[name][key.strip().lower()] = val.strip()
    return result


def norm_title(value):
    value = unicodedata.normalize("NFKC", value).strip().casefold()
    return re.sub(r"^\[\d{1,2}\]\s*", "", value).strip()


def author_names(value):
    return [name.strip() for name in re.split(r"\s*[,，、/&＆;；]\s*", value) if name.strip()]


def weight(authors):
    return 3 if any(name.casefold() in FOCUS for name in authors) else 1


def size_value(value):
    try:
        return tuple(map(int, value.split(",")))
    except ValueError:
        return ()


def unpack_terrain(packed, size):
    """Decode native LZO records and accept the original four-byte zero terminator."""
    pos = 0
    data = bytearray()
    max_bytes = ((size[2] + size[3] + 1) ** 2) * RECORD.size + 4
    while pos < len(packed):
        if pos + 4 > len(packed):
            raise ValueError("short IsoMapPack5 block header")
        length, expected = struct.unpack_from("<HH", packed, pos)
        pos += 4
        if not length or pos + length > len(packed) or len(data) + expected > max_bytes:
            raise ValueError("invalid IsoMapPack5 block length")
        data.extend(lzo1x(packed[pos:pos + length], expected))
        pos += length
    if len(data) % RECORD.size == 4 and data[-4:] == b"\0" * 4:
        del data[-4:]
    if len(data) % RECORD.size:
        raise ValueError("incomplete IsoMapPack5 record")
    return data


def normalized_terrain(packed, theater, size):
    """Hash sorted native art and height, normalizing optional clear records and ice."""
    data = unpack_terrain(packed, size)
    # Skip all-zero filler; reject conflicting duplicates even if one was clear.
    by_cell = {}
    for x, y, tile, sub, level, _ in RECORD.iter_unpack(data):
        if x == y == 0:
            continue
        tile = 0 if tile in (0xFFFF, 0xFFFFFFFF) else tile
        art = (tile, sub, level)
        prior = by_cell.setdefault((x, y), art)
        if prior != art:
            raise ValueError(f"conflicting tile records at {(x, y)}")
    h = hashlib.sha256(f"{theater}/{size}/".encode())
    record = struct.Struct("<HHIBB")
    for xy, art in sorted(by_cell.items()):
        if any(art):
            h.update(record.pack(*xy, *art))
    return h.hexdigest()


def read_map(path, geometry_cache):
    raw = path.read_bytes()
    sec = sections(raw, {b"map", b"basic", b"waypoints", b"isomappack5"})
    meta, basic = sec[b"map"], sec[b"basic"]
    size = size_value(decode(meta.get(b"size", b"")))
    theater = decode(meta.get(b"theater", b"")).lower()
    row = dict(path=str(path.resolve()), file_sha256=digest(raw), theater=theater,
               size=size, local_size=size_value(decode(meta.get(b"localsize", b""))),
               title=decode(basic.get(b"name", b"")), embedded_author=decode(basic.get(b"author", b"")),
               starts={int(k): int(v) for k, v in sec[b"waypoints"].items()
                       if k.isdigit() and int(k) < 8 and v.isdigit() and int(v) > 0})
    try:
        if len(size) != 4 or not sec[b"isomappack5"]:
            raise ValueError("missing map dimensions or IsoMapPack5")
        entries = sec[b"isomappack5"]
        packed = base64.b64decode(b"".join(entries[i] for i in sorted(entries, key=int)), validate=True)
        key = (theater, size, digest(packed))
        if key not in geometry_cache:
            geometry_cache[key] = normalized_terrain(packed, theater, size)
        row["terrain_sha256"] = geometry_cache[key]
    except (ValueError, struct.error, IndexError) as error:
        row.update(terrain_sha256="", terrain_error=str(error))
    return row


def catalog_entries(catalog, game_root, cache):
    ini = configparser.ConfigParser(interpolation=None, strict=False)
    ini.read_string(decode(catalog.read_bytes()))
    entries = []
    for section in ini.sections():
        if not section.casefold().startswith("maps\\"):
            continue
        item = ini[section]
        # Use path components rather than relying on the OS to interpret '\'.
        path = game_root.joinpath(*PureWindowsPath(section + ".map").parts)
        row = read_map(path, cache) if path.is_file() else {}
        starts = {i: int(item[f"waypoint{i}"]) for i in range(8)
                  if item.get(f"waypoint{i}", "").isdigit() and int(item[f"waypoint{i}"]) > 0}
        names = {norm_title(PureWindowsPath(section).stem), norm_title(item.get("Description", ""))}
        if row.get("title"):
            names.add(norm_title(row["title"]))
        entries.append(dict(section=section, author=item.get("Author", "").strip(),
                            names=names - {""}, size=row.get("size") or size_value(item.get("Size", "")),
                            local_size=row.get("local_size") or size_value(item.get("LocalSize", "")),
                            starts=row.get("starts") or starts, theater=row.get("theater", ""),
                            terrain_sha256=row.get("terrain_sha256"), file_sha256=row.get("file_sha256")))
    return entries


def metadata_agrees(row, entry):
    if row["size"] != entry["size"] or row["local_size"] != entry["local_size"]:
        return False
    if entry["theater"] and row["theater"] != entry["theater"]:
        return False
    common = set(row["starts"]) & set(entry["starts"])
    return len(common) >= 2 and all(row["starts"][i] == entry["starts"][i] for i in common)


def assign(row, indices):
    names = {norm_title(Path(row["path"]).stem), norm_title(row["title"])} - {""}
    for key in PROOF_ORDER[:3]:
        if key == "name_size_waypoints":
            possible = {e["section"]: e for name in names for e in indices[key][name]}
            matches = [entry for entry in possible.values() if metadata_agrees(row, entry)]
        else:
            matches = indices[key].get(row[key], [])
        if not matches:
            continue
        # Two catalog entries can describe different game-mode copies of the
        # exact same terrain. Only distinguish their credits by real evidence.
        if len({m["author"].casefold() for m in matches}) > 1:
            same_name = [m for m in matches if m["names"] & names and metadata_agrees(row, m)]
            if same_name:
                matches = same_name
        credits = {m["author"].casefold(): m["author"] for m in matches if m["author"]}
        refs = sorted(m["section"] for m in matches)
        if len(credits) == 1:
            return next(iter(credits.values())), key, refs
        embedded = row["embedded_author"]
        if embedded.casefold() in credits:
            return credits[embedded.casefold()], key, refs
        return "", "conflicting_catalog_credits", refs
    if row["embedded_author"]:
        return row["embedded_author"], "embedded_basic_author", []
    return "", "unresolved", []


def bridge_signature(path):
    """Equal terrain can have distinct bridges, which change legal shoreline context.

    Decode the two planes only for groups which actually collide. Changes in
    ore/resources/decoration do not make a second copy of a contour sample.
    IDs are the native low and high bridges in MapGenBridgeTiles.h.
    """
    names = ("OverlayPack", "OverlayDataPack")
    sec = sections(path.read_bytes(), {n.lower().encode() for n in names})
    ini = {n: {int(k): v.decode("ascii") for k, v in sec[n.lower().encode()].items()} for n in names}
    if not ini[names[0]]:
        return ""
    plane = overlays(ini, names[0])
    bridges = re.compile(b"[\x18\x19\x4a-\x65\xcd-\xe8\xed\xee]")
    points = [(match.start(), match.group()[0]) for match in bridges.finditer(plane)]
    if not points:
        return ""
    frames = overlays(ini, names[1]) if ini[names[1]] else bytes(len(plane))
    return digest(b"".join(struct.pack("<IBB", i, kind, frames[i]) for i, kind in points))


def build(catalog, game_root, sources):
    cache = {}
    entries = catalog_entries(catalog, game_root, cache)
    indices = {field: defaultdict(list) for field in PROOF_ORDER[:3]}
    for entry in entries:
        for field in ("file_sha256", "terrain_sha256"):
            if entry.get(field):
                indices[field][entry[field]].append(entry)
        for name in entry["names"]:
            indices["name_size_waypoints"][name].append(entry)

    rows = []
    for source in sources:
        for path in sorted(source.rglob("*"), key=lambda p: str(p).casefold()):
            if not path.is_file() or path.suffix.casefold() != ".map":
                continue
            row = read_map(path, cache)
            credit, evidence, refs = assign(row, indices)
            authors = author_names(credit)
            row.update(author=credit, authors=authors, evidence=evidence, references=refs,
                       weight=weight(authors), directory=str(source.resolve()))
            rows.append(row)

    by_ground = defaultdict(list)
    for row in rows:
        by_ground[row["terrain_sha256"] or row["file_sha256"]].append(row)
    groups = defaultdict(list)
    for ground, members in by_ground.items():
        for row in members:
            signature = ""
            if len(members) > 1:
                try:
                    signature = bridge_signature(Path(row["path"]))
                except (ValueError, IndexError, struct.error) as error:
                    row["bridge_error"] = str(error)
                    signature = row["file_sha256"]
            group = digest(f"{ground}/{signature}".encode()) if signature else ground
            row["group"] = group
            groups[group].append(row)

    for members in groups.values():
        # A genuinely credited focus author's work is weighted once. The
        # identical terrain in an alternate edition cannot double the weight
        # or erase an explicit coauthor credit on another edition.
        order = {value: i for i, value in enumerate(PROOF_ORDER)}
        best = min(members, key=lambda m: (-m["weight"], order.get(m["evidence"], len(order)), m["path"].casefold()))
        for row in members:
            row["unique"] = row is best
            row["representative"] = best["path"]
        credits = sorted({m["author"] for m in members if m["author"]})
        if len(credits) > 1:
            best["group_credits"] = credits
    unique = [m for m in rows if m["unique"]]
    summary = dict(files=len(rows), unique=len(unique), duplicate_files=len(rows) - len(unique),
                   catalog_sections=len(entries), physical_references=sum(bool(e["file_sha256"]) for e in entries),
                   total_weight=sum(m["weight"] for m in unique),
                   unique_by_theater=Counter(m["theater"] for m in unique),
                   unique_by_weight=Counter(m["weight"] for m in unique),
                   unique_by_author=Counter(m["author"] or "(unknown)" for m in unique),
                   matches_by_evidence=Counter(m["evidence"] for m in rows),
                   terrain_decode_errors=sum("terrain_error" in m for m in rows))
    return dict(catalog=str(catalog.resolve()), roots=[str(s.resolve()) for s in sources],
                focus=sorted(FOCUS), summary=summary, maps=rows)


def author_report(data):
    stats, rows = data["summary"], data["maps"]
    unique = [row for row in rows if row["unique"]]
    lines = ["# 手工地图作者与重复版本", "",
             f"文件 {stats['files']} 份，去重后 {len(unique)} 份，等效图权 {stats['total_weight']}。"
             "每份独立地形只计一次。gooeY_106、handama、Yugram 署名的作品计 3 份图权，合作图同样计 3。", "",
             "| MPMaps.ini 署名或地图内署名 | 雪地 | 温和 | 图权合计 |",
             "|---|---:|---:|---:|"]
    credits = defaultdict(list)
    for row in unique:
        credits[row["author"] or "未确认"].append(row)
    for name, maps in sorted(credits.items(), key=lambda item: (-sum(m["weight"] for m in item[1]), item[0])):
        snow = sum(m["theater"] == "snow" for m in maps)
        temperate = sum(m["theater"] == "temperate" for m in maps)
        lines.append(f"| {name} | {snow} | {temperate} | {sum(m['weight'] for m in maps)} |")
    methods = {"file_sha256": "整文件 SHA-256 相同", "terrain_sha256": "规范化地形 SHA-256 相同",
               "name_size_waypoints": "同名、尺寸及至少两个出生点相符", "embedded_basic_author": "地图自身署名",
               "unresolved": "未确认", "conflicting_catalog_credits": "目录署名冲突"}
    lines.extend(["", "## 匹配证据", ""])
    for method, count in stats["matches_by_evidence"].items():
        lines.append(f"- {methods[method]}，{count} 份。")
    lines.extend(["", "## 地形相同且署名不同的版本", "",
                  "对同一地形核对各版本的署名，其中任一版本明确列有重点作者，该组取 3 倍，只计一次。", ""])
    conflicts = [row for row in unique if row.get("group_credits")]
    for row in conflicts:
        for variant in (member for member in rows if member["group"] == row["group"]):
            lines.append(f"- `{Path(variant['path']).name}` 的登记署名为 {variant['author']}。")
    if not conflicts:
        lines.append("无。")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--catalog", type=Path, required=True)
    parser.add_argument("--game-root", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("sources", type=Path, nargs="+")
    args = parser.parse_args()
    if not args.catalog.is_file() or not all(path.is_dir() for path in args.sources):
        parser.error("catalog or corpus directory not found")
    data = build(args.catalog, args.game_root or args.catalog.resolve().parents[1], args.sources)
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "manifest.json").write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    (args.out / "authors.md").write_text(author_report(data), encoding="utf-8")
    print(json.dumps(data["summary"], ensure_ascii=True, indent=2))


if __name__ == "__main__":
    main()
