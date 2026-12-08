"""Draw the route planner's captured height field and the routes it actually considered."""

import argparse
from collections import defaultdict
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


BACKGROUND = "#141d26"
TEXT = "#eef3f5"
SECONDARY = "#b7c6cd"
WATER = "#436d84"
ROAD = "#ffd05d"
BRIDGE = "#b197ff"
BRIDGE_PORT = "#ff9e66"
GRADE = "#7ef3db"
REJECTED = "#ff6b63"
HEIGHTS = [(232, 221, 187), (198, 182, 131), (125, 156, 114), (64, 108, 89)]


def read_plan(path):
    cells = {}
    paving = {}
    bridge_ports = []
    routes = defaultdict(lambda: {"leg": [], "bridge": [], "viaduct": [], "grade": []})
    rejected = {}
    with path.open(encoding="utf-8") as source:
        header = next(source).split()
        if header[:2] != ["RMG_HIGHWAY_PLAN", "1"]:
            raise ValueError("Unsupported highway plan capture")
        dimensions = tuple(map(int, header[2:]))
        for line in source:
            kind, *fields = line.split()
            if kind == "cell":
                x, y, level, wet = map(int, fields)
                cells[x, y] = level, bool(wet)
            elif kind == "paving":
                x, y, surface = map(int, fields)
                paving[x, y] = surface
            elif kind == "bridgehead-port":
                bridge_ports.append(tuple(map(int, fields)))
            elif kind == "rejected":
                trial, x, y = map(int, fields)
                rejected[trial] = x, y
            else:
                status, trial, *geometry = fields
                routes[status, int(trial)][kind].append(tuple(map(int, geometry)))
    if not cells:
        raise ValueError("Capture has no terrain cells")
    return dimensions, cells, routes, rejected, paving, bridge_ports


def elevation_color(level):
    level = max(0, min(12, level))
    band = min(2, level // 4)
    shade = (level - 4 * band) / 4
    return tuple(round(low + shade * (high - low)) for low, high in zip(HEIGHTS[band], HEIGHTS[band + 1]))


def render(path, output, label, candidate=None):
    (map_width, map_height, layout, attempt), cells, routes, rejected, paving, bridge_ports = read_plan(path)
    accepted = sorted(key for key in routes if key[0] == "accepted")
    trials = sorted(key for key in routes if key[0] == "candidate")
    selected = [("candidate", candidate)] if candidate is not None else accepted or trials[:1]
    if any(key not in routes for key in selected):
        raise ValueError("The requested candidate was not recorded")
    dashed = bool(selected and selected[0][0] == "candidate")

    # Use the same orientation as the native map renderer. All cells sit on
    # one drawing plane here, with color encoding the pre-construction Z.
    # No native cliff faces or tiles from the finished map enter the image.
    plot_width = 1710
    min_x = min(x - y for x, y in cells) - 1
    max_x = max(x - y for x, y in cells) + 1
    min_y = min(x + y for x, y in cells) - 1
    max_y = max(x + y for x, y in cells) + 1
    scale = min(plot_width / (max_x - min_x), 1700 / (max_y - min_y))
    half = scale / 2
    top = 128
    bottom = top + round((max_y - min_y) * half)
    margin = (1800 - (max_x - min_x) * scale) / 2
    image = Image.new("RGB", (1800, bottom + 110), BACKGROUND)
    draw = ImageDraw.Draw(image)

    def point(x, y):
        return round(margin + (x - y - min_x) * scale), round(top + (x + y - min_y) * half)

    for (x, y), (level, wet) in cells.items():
        left, fore = point(x - .5, y + .5), point(x + .5, y + .5)
        right, rear = point(x + .5, y - .5), point(x - .5, y - .5)
        material = WATER if wet else elevation_color(level)
        if (x, y) in paving:
            material = (ROAD, GRADE, BRIDGE)[paving[x, y]]
        draw.polygon([left, rear, right, fore], fill=material)

    def line(a, b, color, width, intermittent=False):
        start, end = point(*a), point(*b)
        if not intermittent:
            draw.line([start, end], fill=color, width=width)
            return
        dx, dy = end[0] - start[0], end[1] - start[1]
        length = max(1, (dx * dx + dy * dy) ** .5)
        for n in range(0, round(length), 22):
            segment = [(start[0] + t * dx / length, start[1] + t * dy / length)
                       for t in (n, min(n + 13, length))]
            draw.line(segment, fill=color, width=width)

    for key in selected:
        for kind, color in (("leg", ROAD), ("bridge", BRIDGE), ("viaduct", BRIDGE)):
            for x1, y1, x2, y2, start_exit, end_exit in routes[key][kind]:
                line((x1, y1), (x2, y2), BACKGROUND, 12, dashed)
                line((x1, y1), (x2, y2), color, 7, dashed)
                for exit_at, x, y in ((start_exit, x1, y1), (end_exit, x2, y2)):
                    if exit_at:
                        xx, yy = point(x, y)
                        draw.ellipse((xx - 8, yy - 8, xx + 8, yy + 8), fill=BACKGROUND, outline=ROAD, width=3)
        for x, y, dx, dy in routes[key]["grade"]:
            line((x, y), (x + 4 * dx, y + 4 * dy), GRADE, 4)
            xx, yy = point(x, y)
            draw.ellipse((xx - 6, yy - 6, xx + 6, yy + 6), fill=GRADE, outline=BACKGROUND, width=2)

    for x, y, direction, _side, _datum in bridge_ports:
        dx, dy = ((0, -1), (1, 0), (0, 1), (-1, 0))[direction]
        line((x, y), (x + dx * 1.5, y + dy * 1.5), BACKGROUND, 6)
        line((x, y), (x + dx * 1.5, y + dy * 1.5), BRIDGE_PORT, 3)
        xx, yy = point(x, y)
        draw.ellipse((xx - 4, yy - 4, xx + 4, yy + 4), fill=BRIDGE_PORT, outline=BACKGROUND)

    font_file = "C:/Windows/Fonts/msyh.ttc"
    title_font = ImageFont.truetype(font_file, 38)
    body_font = ImageFont.truetype(font_file, 23)
    legend_font = ImageFont.truetype(font_file, 20)
    status = f"高程勘察通过 {len(accepted)} 条候选" if accepted else "本轮未定稿"
    if dashed:
        number = selected[0][1]
        status += f"  ·  显示第 {number} 条送验路线"
        if number in rejected:
            x, y = rejected[number]
            xx, yy = point(x, y)
            for direction in (-1, 1):
                mark = [(xx - 10, yy - direction * 10), (xx + 10, yy + direction * 10)]
                draw.line(mark, fill=BACKGROUND, width=10)
                draw.line(mark, fill=REJECTED, width=6)
            status += f"  ·  坡口 ({x}, {y}) 拟合失败"
    if not selected and not paving:
        status = "高程阶段没有提出可送验的线路"
    if paving:
        status = f"已验证 {len(paving)} 格原生公路占地"
        if bridge_ports:
            status += f"  ·  {len(bridge_ports) // 2} 个固定桥头"
    title = "公路施工定稿 · 首次铺崖前" if paving else "公路候选 · 高程勘察"
    draw.text((45, 20), title, font=title_font, fill=TEXT)
    draw.text((46, 76), f"{label}  ·  {map_width}×{map_height}  ·  {status}", font=body_font, fill=SECONDARY)

    x = 48
    y = bottom + 16
    road_label = "定稿公路" if paving else "送验路线（虚线）" if dashed else "勘察通过的候选"
    legend = [("水面", WATER), ("高程 0", HEIGHTS[0]), ("4", HEIGHTS[1]), ("8", HEIGHTS[2]), ("12", HEIGHTS[3]),
              (road_label, ROAD), ("桥跨", BRIDGE), ("公路坡面", GRADE)]
    if bridge_ports:
        legend.append(("桥头接崖端口", BRIDGE_PORT))
    if dashed and selected[0][1] in rejected:
        legend.append(("拟合失败", REJECTED))
    for name, color in legend:
        draw.rounded_rectangle((x, y + 6, x + 22, y + 21), radius=3, fill=color)
        draw.text((x + 30, y), name, font=legend_font, fill=TEXT)
        x += round(draw.textlength(name, font=legend_font)) + 55
    draw.text((48, y + 46), f"首轮铺崖前的实采高程和计划水面  ·  布局 {layout}  ·  区域尝试 {attempt}",
              font=legend_font, fill=SECONDARY)
    output.parent.mkdir(parents=True, exist_ok=True)
    image.save(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--label", required=True)
    parser.add_argument("--candidate", type=int)
    args = parser.parse_args()
    render(args.capture, args.output, args.label, args.candidate)
