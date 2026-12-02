"""Extract locally validated native contour chains for the hand-authored terrain study.

The state cache contains only IsoMapPack5 terrain. A tree or ore overlay is
irrelevant to contour geometry. Unspecified playable cells are native clear ground.
Pass both theater map directories and optionally individual generator exports.
"""
import argparse
import base64
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

from CorpusAuthors import RECORD, sections, unpack_terrain


def fingerprint(paths, base):
    """Frame names and bytes so a renamed/added/deleted theater tile invalidates its cache."""
    digest = hashlib.sha256()
    for path in sorted(paths):
        name = path.relative_to(base).as_posix().encode("utf-8")
        digest.update(len(name).to_bytes(4,"little"))
        digest.update(name)
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def provenance(assets, ramps, checker, states_only):
    tools = Path(__file__).resolve().parent
    # Input adapters and LZO implementation determine the verified state cache.
    decoder = fingerprint([Path(__file__).resolve(),tools/"CorpusAuthors.py",tools/"CheckTerrain.py"], tools)
    result = {"decoder_sha256":decoder}
    if not states_only:
        result["checker_sha256"] = hashlib.sha256(checker.read_bytes()).hexdigest()
        result["ini_sha256"] = fingerprint((assets/"ini").glob("*.ini"), assets)
        result["ramp_overrides_sha256"] = fingerprint(ramps.glob("ramp*.tem"), ramps)
        for theater,ext in (("snow","sno"),("temperate","tem")):
            result[theater+"_sha256"] = fingerprint((assets/theater).glob("*."+ext),assets)
    return result


def state_cache(path, destination):
    entries = sections(path.read_bytes(), {b"map", b"isomappack5"})
    meta = entries[b"map"]
    size = tuple(map(int, meta[b"size"].split(b",")))
    theater = meta[b"theater"].decode("ascii").lower()
    if len(size) != 4 or theater not in ("snow", "temperate"):
        raise ValueError("unsupported map or theater")
    w, h = size[2:]
    if not 1 <= w <= 256 or not 1 <= h <= 256:
        raise ValueError("unsupported map extent")
    parts = entries[b"isomappack5"]
    packed = base64.b64decode(b"".join(parts[i] for i in sorted(parts, key=int)), validate=True)
    cells, outside, identical = {}, 0, 0
    for x, y, tile, sub, level, ice in RECORD.iter_unpack(unpack_terrain(packed, size)):
        if not (w < x+y <= w+2*h and abs(x-y) < w):
            outside += 1
            continue
        cell = (0 if tile in (0xFFFF, 0xFFFFFFFF) else tile, sub, level)
        if (x, y) in cells:
            if cells[x, y] != cell:
                raise ValueError(f"conflicting native records at {x},{y}")
            identical += 1
        cells[x, y] = cell
    state = [f"{w} {h} 0"]
    state.extend(f"{x} {y} {tile} {sub} {level}" for (x,y),(tile,sub,level) in cells.items())
    data = ("\n".join(state)+"\n").encode("ascii")
    temp = destination.with_suffix(".part")
    temp.write_bytes(gzip.compress(data, compresslevel=1, mtime=0))
    temp.replace(destination)
    return dict(theater=theater, outside_records=outside, identical_records=identical,
                omitted_clear_cells=(2*w-1)*h-len(cells), input_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def extract(job):
    path, group, output, assets, ramps, checker, states_only, sources, refresh = job
    ident = hashlib.sha256(path.as_posix().casefold().encode("utf-8")).hexdigest()[:20]
    result = output / (ident + ".json")
    state = output / (ident + ".state.gz")
    metadata = output / (ident + ".input.json")
    row = dict(path=str(path), file=result.name, group=group)
    try:
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        info = json.loads(metadata.read_text(encoding="utf-8")) if metadata.exists() else {}
        if (refresh or not state.exists() or info.get("input_sha256") != digest
                or info.get("decoder_sha256") != sources["decoder_sha256"]):
            info = state_cache(path, state)
            info["decoder_sha256"] = sources["decoder_sha256"]
            metadata.write_text(json.dumps(info), encoding="utf-8")
        row.update(info)
        if not states_only:
            if result.exists() and not refresh:
                old = json.loads(result.read_bytes())
                if old.get("sources") == sources and old.get("input_sha256") == digest:
                    return dict(row, status="ok")
            with tempfile.TemporaryDirectory(prefix="rmg-corpus-") as tmp:
                native = Path(tmp)/"terrain.txt"
                terrain = gzip.decompress(state.read_bytes())
                native.write_bytes(terrain)
                args = [checker, "--corpus", assets/"ini", assets/info["theater"], ramps,
                        str(int(info["theater"]=="snow")), native]
                run = subprocess.run(args, capture_output=True, check=False)
                if run.returncode:
                    raise ValueError(f"native checker exit {run.returncode}: {run.stderr.decode(errors='replace')[:350]}")
                payload = json.loads(run.stdout)
                payload["coverage"]["input_cells_by_tile"] = Counter(
                    int(line.split()[2]) for line in terrain.splitlines()[1:])
            payload.update(checker_sha256=sources["checker_sha256"],sources=sources,input_sha256=digest)
            temp = result.with_suffix(".part")
            temp.write_text(json.dumps(payload, separators=(",",":")), encoding="utf-8")
            temp.replace(result)
        row["status"] = "state" if states_only else "ok"
    except (ValueError, OSError, KeyError, UnicodeError) as error:
        row.update(status="error", error=str(error))
    return row


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sources", type=Path, nargs="+", help="directories of .map files and/or single generated .yrm controls")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--assets", required=True, type=Path)
    parser.add_argument("--ramps", type=Path, default=root/"Release/Resources/HighPriority")
    parser.add_argument("--checker", type=Path, default=root/"MapGenerator/Release/Tests/TerrainConnectionCheck.exe")
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--states-only", action="store_true")
    parser.add_argument("--refresh", action="store_true", help="rebuild every state and native contour cache")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    sources = provenance(args.assets,args.ramps,args.checker,args.states_only)
    jobs = []
    for source in args.sources:
        paths = sorted(source.rglob("*.map")) if source.is_dir() else [source]
        for path in paths:
            jobs.append((path.resolve(), "hand" if source.is_dir() else "generated",
                         args.output,args.assets,args.ramps,args.checker,args.states_only,sources,args.refresh))
    with ProcessPoolExecutor(args.workers) as pool:
        rows = []
        for i,row in enumerate(pool.map(extract,jobs), 1):
            rows.append(row)
            if row["status"] == "error":
                print(f"{i}: {row['path']}: {row['error']}", flush=True)
            elif i%50==0:
                print(f"{i}/{len(jobs)}",flush=True)
    dest = args.output/("states-index.json" if args.states_only else "index.json")
    dest.write_text(json.dumps(rows,ensure_ascii=False,indent=1),encoding="utf-8")
    if not args.states_only:
        (args.output/"sources.json").write_text(json.dumps(sources,indent=2),encoding="utf-8")
    return 1 if any(row["status"]=="error" for row in rows) else 0


if __name__=="__main__":
    raise SystemExit(main())
