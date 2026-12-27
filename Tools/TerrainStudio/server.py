"""Local-only Terrain Studio. No remote assets, package manager or upload service."""
import argparse
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import secrets
import subprocess
import tempfile
import threading
import webbrowser

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUTPUT = ROOT / "Release" / "TerrainStudio"
STATIC = {"index.html": "text/html", "studio.css": "text/css",
          "studio.js": "text/javascript", "geometry.js": "text/javascript",
          "examples/gameplay.terrain.svg": "image/svg+xml",
          "examples/waterfall.terrain.svg": "image/svg+xml", "examples/valley.terrain.svg": "image/svg+xml",
          "examples/river.terrain.svg": "image/svg+xml", "examples/islands.terrain.svg": "image/svg+xml"}
ARTIFACTS = {"map.yrm": "application/octet-stream", "map.plan.svg": "image/svg+xml",
             "preview.jpg": "image/jpeg"}
LIMITS = {"seed": (0, 4294967295), "connectivity": (0, 100), "start-area": (36, 4000),
          "veg": (0, 100), "ore": (0, 100), "surface-density": (0, 100),
          "terrain-wave": (0, 100), "roads": (0, 100), "highways": (0, 100),
          "slopes": (0, 100), "wetness": (0, 100), "tech": (0, 1)}
BUSY = threading.Lock()


def source_roots():
    yield ROOT
    # Submodule worktrees may share the parent checkout's read-only game art.
    link = ROOT / ".git"
    if link.is_file():
        gitdir = (ROOT / link.read_text(encoding="utf-8").strip().removeprefix("gitdir: ")).resolve()
        for directory in gitdir.parents:
            if directory.name == ".git":
                yield directory.parent / "MapGenerator"
                break


def locate(args):
    roots = list(source_roots())
    if not args.cli:
        args.cli = ROOT / "Release/NewGenerator/Win32/Release/NewGeneratorCli.exe"
    if not args.ini:
        args.ini = ROOT / "相关INI/temperatmd.ini"
    for root in roots:
        for path in [root / "Release/NewGeneratorAssets/tiles",
                     root.parent / "Release/MapGenerator-master/Tile资源/温和",
                     root / "Release/MapGenerator-master/Tile资源/温和"]:
            if not args.tiles and (path / "cliff01.tem").is_file():
                args.tiles = path
        if not args.renderer and (root / "Release/MapGeneratorCli.exe").is_file():
            args.renderer = root / "Release/MapGeneratorCli.exe"
        if not args.fa2 and (root.parent / "Release/fa2extra.mix").is_file():
            args.fa2 = root.parent / "Release"
    for key in ("cli", "ini", "tiles", "renderer", "fa2", "game"):
        if value := getattr(args, key):
            setattr(args, key, value.resolve())
    return args


def execute(command, directory, log):
    result = subprocess.run([str(x) for x in command], cwd=directory, timeout=180,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, check=False,
                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    text = result.stdout.decode("utf-8", errors="replace")
    (directory / log).write_text(text, encoding="utf-8")
    if result.returncode:
        raise ValueError(text[-1400:] or f"进程退出码 {result.returncode}")
    return text


def generate(args, action, body, folder):
    if not args.cli.is_file():
        raise ValueError("未找到独立 Release 生成器。请先构建 NewGenerator。")
    if not isinstance(body, dict) or not isinstance(body.get("svg"), str):
        raise ValueError("需要 SVG 设计稿")
    source = folder / ("input.svg" if action == "import" else "design.terrain.svg")
    source.write_text(body["svg"], encoding="utf-8")
    cmd = [args.cli, "--design", source]
    if action == "import":
        design = folder / "design.terrain.svg"
        execute(cmd + ["--regions-only", "--export-design", design], folder, "import.log")
        return {"svg": design.read_text(encoding="utf-8")}
    if not args.tiles or not (args.tiles / "cliff01.tem").is_file() or not args.ini.is_file():
        raise ValueError("温和素材不完整，请用 --tiles 和 --ini 指定素材路径。")
    cmd += ["--ini", args.ini, "--tiles", args.tiles, "--out", folder / "map.yrm"]
    options = body.get("options", {})
    if not isinstance(options, dict):
        raise ValueError("无效的参数")
    for key, value in options.items():
        if key not in LIMITS or type(value) is not int or not LIMITS[key][0] <= value <= LIMITS[key][1]:
            raise ValueError(f"参数超出范围 {key}")
        cmd += ["--user-seed" if key == "seed" else "--" + key, value]
    if action == "plan":
        cmd.append("--plan-only")
    if body.get("stages") is True:
        cmd += ["--stages", folder / "stages"]
    (folder / "options.json").write_text(json.dumps(options, indent=2), encoding="utf-8")
    log = execute(cmd, folder, "generator.log")
    url = "/maps/" + folder.name + "/"
    reply = {"plan": url + "map.plan.svg", "id": folder.name, "log": log[-800:],
             "advisories": re.findall(r"^ADVISORY ([^\r\n]+)", log, re.M),
             "minerals": re.findall(r"^MINERAL (\S+) target=(\d+) actual=(\d+) cells=(\d+)(?: pillars=(\d+))?", log, re.M)}
    if action == "generate":
        reply["map"] = url + "map.yrm"
        if args.renderer and args.fa2:
            command = [args.renderer, "--render-map", folder / "map.yrm", "--render-output", folder / "preview.jpg",
                       "--render-size", "localsize", "--fa2-root", args.fa2]
            if body.get("markPlayers") is True:
                command.append("--mark-players")
            if body.get("highlightOre") is True:
                command.append("--emphasize-ore")
            if args.game:
                command += ["--game-root", args.game]
            try:
                execute(command, folder, "render.log")
                if (folder / "preview.jpg").is_file():
                    reply["image"] = url + "preview.jpg"
            except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
                reply["renderError"] = str(exc)[-300:]
    return reply


class Handler(BaseHTTPRequestHandler):
    def send_data(self, data, mime, status=200):
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'; img-src 'self' blob: data:; "
                         "style-src 'self' 'unsafe-inline'; object-src 'none'; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(data)

    def reply(self, data, status=200):
        self.send_data(json.dumps(data, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8", status)

    def do_GET(self):
        if self.headers.get("Host") != self.server.host:
            return self.send_error(403)
        name = self.path[1:] or "index.html"
        if name in STATIC:
            return self.send_data((HERE / name).read_bytes(), STATIC[name] + "; charset=utf-8")
        if name == "favicon.ico":
            return self.send_data(b"", "image/x-icon", 204)
        match = re.fullmatch(r"maps/(\d{8}-\d{6}-[0-9a-f]{12})/([a-z.]+)", name)
        if match and match[2] in ARTIFACTS:
            path = OUTPUT / match[1] / match[2]
            if path.is_file() and path.resolve().is_relative_to(OUTPUT.resolve()):
                return self.send_data(path.read_bytes(), ARTIFACTS[match[2]])
        self.send_error(404)

    def do_POST(self):
        if (self.headers.get("Host") != self.server.host or
                self.headers.get("Origin") != "http://" + self.server.host or
                self.headers.get_content_type() != "application/json"):
            return self.send_error(403)
        action = self.path.removeprefix("/api/")
        if action not in {"import", "plan", "generate"}:
            return self.send_error(404)
        if not BUSY.acquire(blocking=False):
            return self.reply({"error": "正在生成另一张地图，请稍后再试。"}, 409)
        folder = None
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 10 * 1024 * 1024:
                raise ValueError("请求过大或为空")
            body = json.loads(self.rfile.read(length).decode("utf-8"))
            if action == "import":
                with tempfile.TemporaryDirectory(prefix="terrain-svg-") as tmp:
                    result = generate(self.server.args, action, body, Path(tmp))
            else:
                folder = OUTPUT / (datetime.now().strftime("%Y%m%d-%H%M%S-") + secrets.token_hex(6))
                folder.mkdir(parents=True)
                result = generate(self.server.args, action, body, folder)
            self.reply(result)
        except (ValueError, OSError, subprocess.TimeoutExpired) as exc:
            self.reply({"error": str(exc), "id": folder.name if folder else None}, 400)
        finally:
            BUSY.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("cli", "ini", "tiles", "renderer", "fa2", "game"):
        parser.add_argument("--" + key, type=Path)
    parser.add_argument("--port", type=int, default=0)
    parser.add_argument("--no-browser", action="store_true")
    args = locate(parser.parse_args())
    with ThreadingHTTPServer(("127.0.0.1", args.port), Handler) as server:
        server.host = f"127.0.0.1:{server.server_port}"
        server.args = args
        url = "http://" + server.host + "/"
        print("Terrain Studio", url, "\n", OUTPUT, flush=True)
        if not args.no_browser:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
