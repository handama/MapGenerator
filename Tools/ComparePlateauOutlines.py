"""Compare entire four-connected plateau silhouettes at one generation stage.

Use before-highways snapshots from matching parameters. An anchor selects the
baseline plateau. Later stages select the component with greatest overlap with
that baseline. The overlap count and number of intersecting components expose
splits and replacements. Measurements use original grid cells, before rendering.
"""
import argparse
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


def components(state, level):
    high = set()
    with state.open(encoding="utf-8-sig") as lines:
        next(lines)
        for line in lines:
            x, y, _, _, z = map(int, line.split()[:5])
            if z >= level:
                high.add((x, y))
    bodies = []
    while high:
        queue = [high.pop()]
        for x, y in queue:
            for at in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if at in high:
                    high.remove(at)
                    queue.append(at)
        bodies.append(set(queue))
    return bodies


def bounds(cells):
    xs, ys = zip(*cells)
    return min(xs), min(ys), max(xs), max(ys)


def convex_fill(cells):
    """Use the corners of full tiles, so an exact rectangle scores 100%."""
    corners = sorted({(x + dx, y + dy) for x, y in cells for dx, dy in
                      ((0, 0), (0, 1), (1, 0), (1, 1))})

    def half(points):
        edge = []
        for x, y in points:
            while len(edge) >= 2:
                (ax, ay), (bx, by) = edge[-2:]
                if (bx - ax) * (y - ay) > (by - ay) * (x - ax):
                    break
                edge.pop()
            edge.append((x, y))
        return edge[:-1]

    hull = half(corners) + half(reversed(corners))
    double_area = sum(x * ny - y * nx for (x, y), (nx, ny)
                      in zip(hull, hull[1:] + hull[:1]))
    return 2 * len(cells) / abs(double_area)


def font(size):
    for name in ("msyh.ttc", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("states", type=Path, nargs="+")
    parser.add_argument("--label", action="append", required=True, help="one per input")
    parser.add_argument("--at", action="append", required=True, metavar="X,Y")
    parser.add_argument("--level", type=int, default=4)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if len(args.states) != len(args.label):
        parser.error("each input must have a label")
    catalogs = [components(state, args.level) for state in args.states]
    rows = []
    for anchor in args.at:
        at = tuple(map(int, anchor.split(",")))
        reference = next((body for body in catalogs[0] if at in body), None)
        if not reference:
            parser.error(f"anchor {anchor} is outside the reference high ground")
        row = []
        for bodies, label in zip(catalogs, args.label):
            matches = [(len(reference & body), body) for body in bodies if not body.isdisjoint(reference)]
            matches.sort(key=lambda pair: (-pair[0], min(pair[1])))
            row.append(matches)
            if matches:
                overlap, body = matches[0]
                x0, y0, x1, y1 = bounds(body)
                print(f"{anchor} {label} area={len(body)} size={x1-x0+1}x{y1-y0+1} "
                      f"hull_fill={convex_fill(body):.3f} overlap={overlap}/{len(reference)} "
                      f"intersecting_components={len(matches)}")
            else:
                print(f"{anchor} {label} no overlapping high ground")
        rows.append(row)

    # Equal tile size across all panels. Align each row at the same world
    # origin, with map Y along the page, as in the feedback silhouettes.
    extents = [bounds(set.union(*(body for matches in row for _, body in matches[:1])))
               for row in rows]
    tile = max(1, min(8, math.floor(670 / max(y1-y0+1 for _, y0, _, y1 in extents)),
                      math.floor(210 / max(x1-x0+1 for x0, _, x1, _ in extents))))
    width = max(345, max(y1-y0+1 for _, y0, _, y1 in extents)*tile+32)
    header, margin = 68, 18
    heights = [(x1-x0+1)*tile+85 for x0, _, x1, _ in extents]
    image = Image.new("RGB", (2*margin+len(args.states)*width, header+sum(heights)), "#faf8f3")
    draw = ImageDraw.Draw(image)
    draw.text((margin, 7), f"铺主路前的完整高地   ·   高度 ≥ {args.level}   ·   同比例，Y 轴向右",
              fill="#243f3b", font=font(22))
    for i, label in enumerate(args.label):
        draw.text((margin+i*width, 42), label, fill="#39574f", font=font(16))
    top = header
    for row, anchor, (x0, y0, _, _), height in zip(rows, args.at, extents, heights):
        for i, matches in enumerate(row):
            left = margin+i*width
            draw.line((left, top, left+width-12, top), fill="#b4c8bd")
            if not matches:
                draw.text((left, top+12), "原位置无重叠高地", fill="#573c2a", font=font(15))
                continue
            overlap, body = matches[0]
            for x, y in body:
                px, py = left+8+(y-y0)*tile, top+9+(x-x0)*tile
                draw.rectangle((px, py, px+tile-1, py+tile-1), fill="#956341")
            bx, by, ex, ey = bounds(body)
            draw.text((left, top+height-62), f"{ex-bx+1} × {ey-by+1} 格   面积 {len(body)}",
                      fill="#253d37", font=font(17))
            draw.text((left, top+height-37),
                      f"凸包填充 {convex_fill(body):.0%}   重合 {overlap} 格   原锚点 {anchor}",
                      fill="#57706a", font=font(13))
        top += height
    args.out.parent.mkdir(parents=True, exist_ok=True)
    image.save(args.out)


if __name__ == "__main__":
    main()
