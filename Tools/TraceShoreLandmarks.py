"""Trace the four stock long shore sprites at native resolution and calibrate their half-cell review paths."""
import argparse
import hashlib
import json
from pathlib import Path
import struct

import contourpy
import numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import gaussian_filter

from PreviewHarness.preview_render import decode_frame


PORTS = {41: [(0, 3.5), (4, .5)], 42: [(1, 4.5), (7, 1.5)]}


def load_sprite(path, palette):
    data = path.read_bytes()
    width, height = struct.unpack_from("<ii", data)
    fragments = []
    for sub in range(width * height):
        x, y = sub % width, sub // width
        for rgb, mask, dx, dy in decode_frame(data, path.name, sub, palette):
            fragments.append((x + y, (x-y)*30+dx, (x+y)*15+dy, rgb, mask))
    left = min(piece[1] for piece in fragments)
    top = min(piece[2] for piece in fragments)
    size = (max(x + rgb.width for _, x, _, rgb, _ in fragments) - left,
            max(y + rgb.height for _, _, y, rgb, _ in fragments) - top)
    sprite = Image.new("RGB", size, (28, 34, 38))
    mask = Image.new("L", size)
    for _, x, y, rgb, alpha in sorted(fragments, key=lambda p: p[:3]):
        sprite.paste(rgb, (x-left, y-top), alpha)
        mask.paste(255, (x-left, y-top, x-left+rgb.width, y-top+rgb.height), alpha)
    return sprite, np.asarray(mask) > 0, np.array([30-left, 15-top])


def simplify(points, tolerance=.35):
    """Keep turns larger than the half-cell measurement resolution in map-plane distance."""
    delta = points[-1] - points[0]
    t = np.clip((points - points[0]) @ delta / max(1.e-9, delta @ delta), 0., 1.)
    distance = np.linalg.norm(points - (points[0] + t[:, None]*delta), axis=1)
    index = int(distance.argmax())
    if distance[index] <= tolerance:
        return [points[0], points[-1]]
    return simplify(points[:index+1], tolerance)[:-1] + simplify(points[index:], tolerance)


def trace(path, palette, snow, slot, output):
    sprite, valid, origin = load_sprite(path, palette)
    rgb = np.asarray(sprite, dtype=float)
    # The warm shore changes from yellow sand to green shallows. On the snow
    # sheets the persistent bank is the light ice to blue water transition.
    # Normalized filtering keeps transparent diamond rims out of the water mask.
    field = rgb[:, :, 0]-145 if snow else rgb[:, :, 0]-rgb[:, :, 1]-8
    field = gaussian_filter(np.where(valid, field, 0.), 4) / np.maximum(.001, gaussian_filter(valid.astype(float), 4))
    curves = contourpy.contour_generator(z=np.ma.array(field, mask=~valid)).lines(0)
    projection = np.array([[30, 15], [-30, 15]])
    ports = np.array(PORTS[slot])
    screen = ports @ projection + origin
    # Traverse the connected shore crossing the sprite. A foam patch or a
    # crack intersecting a scanline cannot join the two opposite tile edges.
    def cost(line):
        ends = line[[0, -1]]
        return min(np.linalg.norm(ends-screen, axis=1).sum(), np.linalg.norm(ends-screen[::-1], axis=1).sum())
    raw = min(curves, key=cost)
    if np.linalg.norm(raw[0]-screen[0]) > np.linalg.norm(raw[-1]-screen[0]):
        raw = raw[::-1]
    if max(np.linalg.norm(raw[[0, -1]]-screen, axis=1)) > 25:
        raise ValueError(f"No continuous waterline at both native ports in {path}")
    # Native ports use the dry-side seam. Blend that offset out over the
    # nearest 45 art pixels at each end. The interior stays on the observed
    # waterline even when the two seams have different subcell offsets.
    stations = np.r_[0., np.linalg.norm(np.diff(raw, axis=0), axis=1).cumsum()]
    start = np.maximum(0., 1.-stations/45.)[:, None]
    end = np.maximum(0., 1.-(stations[-1]-stations)/45.)[:, None]
    registered = raw + start*(screen[0]-raw[0]) + end*(screen[-1]-raw[-1])
    native = (registered - origin) @ np.linalg.inv(projection)
    doubled = []
    for p in np.rint(2*np.array(simplify(native))).astype(int).tolist():
        if doubled and doubled[-1] == p:
            continue
        doubled.append(p)
    name = f'{"snow" if snow else "temperate"}{slot}'
    sprite.save(output / f"{name}.png")
    # Alongside the unaltered original, this overlay separates the optical
    # boundary (yellow) from the port-aligned measurement polyline (cyan).
    zoom = 2
    overlay = sprite.resize((sprite.width*zoom, sprite.height*zoom), Image.Resampling.NEAREST)
    draw = ImageDraw.Draw(overlay)
    draw.line([tuple(p*zoom) for p in raw], fill="#ffff32", width=2)
    measured = np.array(doubled) @ projection / 2 + origin
    draw.line([tuple(p*zoom) for p in measured], fill="#41f4ff", width=2)
    for p in [measured[0], measured[-1]]:
        x,y = p*zoom
        draw.ellipse((x-4,y-4,x+4,y+4), fill="#ff5092")
    overlay.save(output / f"{name}-trace.png")
    return dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest(), port_pixels=screen.tolist(),
                raw_pixel_path=np.round(raw, 3).tolist(), half_cell_path=doubled)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("temperate", "snow", "palettes", "output"):
        parser.add_argument("--"+key, required=True, type=Path)
    parser.add_argument("--header", type=Path, help="Regenerate the released C++ half-cell sample arrays")
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    header = ["// Generated by Tools/TraceShoreLandmarks.py from the stock TMP + theater palettes.",
              "// Ordered half-cell coordinates in the dry port reference frame. The two ports are included."]
    records = {}
    for theater in ("temperate", "snow"):
        snow = theater == "snow"
        pal = (args.palettes/("isosno.pal" if snow else "isotem.pal")).read_bytes()
        for slot in (41, 42):
            path = getattr(args,theater)/f"shore{slot}.{'sno' if snow else 'tem'}"
            record = trace(path, [min(255, v*4) for v in pal], snow, slot, args.output)
            records[f"{theater}{slot}"] = record
            values = ", ".join("{%d,%d}" % tuple(p) for p in record["half_cell_path"])
            header.append(f"constexpr XY {theater}Shore{slot}[] = {{{values}}};")
    (args.output/"traces.json").write_text(json.dumps(records, indent=1), encoding="utf8")
    if args.header:
        args.header.write_text("\n".join(header)+"\n", encoding="utf8")


if __name__ == "__main__":
    main()
