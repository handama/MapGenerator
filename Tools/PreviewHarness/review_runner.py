from __future__ import annotations

import json
import os
import re
import secrets
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, dataclass, replace
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
# Reviews use the QA harness for per-map diagnostics and tile-family metadata.
EXE = ROOT / 'MapGenerator/Release/PreviewHarness/QA/Win32/PreviewHarness.exe'
CREATE_NO_WINDOW = getattr(subprocess, 'CREATE_NO_WINDOW', 0)
LAND_TYPES = ('inland', 'mountainous', 'archipelago', 'continent', 'team-continent')
DENSITY_FIELDS = ('water', 'cliffs', 'connectivity', 'vegetation', 'ore', 'slopes', 'roads', 'highways')
RENDER_MODES = ('framework', 'normal')


@dataclass(frozen=True)
class MapSettings:
    width: int = 80
    height: int = 120
    land: str = 'inland'
    water: int = 31
    cliffs: int = 100
    connectivity: int = 100
    vegetation: int = 37
    ore: int = 0
    slopes: int = 83
    roads: int = 100
    highways: int = 0
    tech: bool = False
    players: int = 2
    starting_area: int = 400

    def __post_init__(self):
        if type(self.width) is not int or type(self.height) is not int or self.width < 8 or self.height < 13:
            raise ValueError('地图宽至少 8，高至少 13。')
        # The exported overlay planes are 512 x 512; the diamond's last Y is W+2H-1.
        if self.width + 2 * self.height > 512:
            raise ValueError('导出 .yrm 时，宽加两倍高度最多 512。')
        if self.land not in LAND_TYPES:
            raise ValueError('invalid land type')
        for name in DENSITY_FIELDS:
            value = getattr(self, name)
            if type(value) is not int or not 0 <= value <= 100:
                raise ValueError(f'{name} must be an integer from 0 to 100')
        if type(self.players) is not int or not 0 <= self.players <= 8:
            raise ValueError('玩家数须为 0 到 8。')
        if type(self.starting_area) is not int or self.starting_area < 36:
            raise ValueError('出生区面积至少为 36 格。')
        if self.players * self.starting_area > 2 * (self.width - 4) * (self.height - 12):
            raise ValueError('出生区总面积超过可用地图面积。')
        if type(self.tech) is not bool:
            raise ValueError('tech must be a boolean')


@dataclass(frozen=True)
class MapResult:
    index: int
    seed: int
    folder: Path
    status: str
    detail: str
    image: Path | None
    generation_ms: int | None
    map_file: Path | None
    settings: MapSettings


def _json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, default=str) + '\n', encoding='utf-8')


def _contour_style_notice(report: Path) -> tuple[str, list[str]]:
    labels = {
        'cliff_direction_run': ('同向长崖', 'Cliff length', '格'),
        'cliff_sustained_direction': ('崖线走势近直', 'Cliff direction score', '%'),
        'cliff_broad_heading': ('崖线整体近直或呈单一弧线', 'Long straight or smooth cliff', '格'),
        'cliff_medium_heading': ('中段崖线整体近直', 'Nearly straight cliff reach', '格'),
        'cliff_tiny_enclosed_floor': ('悬崖封出过小凹坑', 'Enclosed cliff floor', '格'),
        'cliff_geometry_run': ('连续同形崖', 'Repeated cliff shape', '片'),
        'shore_pattern_run': ('周期重复岸线', 'Repeated shore pattern', '格'),
        'shore_direction_run': ('同向长岸', 'Shore length', '格'),
        'shore_sustained_direction': ('岸线走势近直', 'Shore direction score', '%'),
        'cliff_pattern_run': ('周期重复崖线', 'Repeated cliff pattern', '格'),
        'shore_geometry_run': ('连续同形岸', 'Repeated shore shape', '片'),
        'cliff_corner_repeat': ('周期重复崖角', 'Repeated cliff corner pair', '组'),
        'cliff_adjacent_corner_repeat': ('相邻同型崖角', 'Adjacent matching cliff corners', '个'),
        'cliff_horizontal_repeat': ('重复横向崖面', 'Repeated horizontal cliff face', '片'),
        'cliff_water_horizontal_repeat': ('重复横向水崖', 'Repeated horizontal water cliff face', '片'),
        'shore_corner_repeat': ('周期重复岸角', 'Repeated shore corner pair', '组'),
    }
    try:
        audit = json.loads(report.read_text(encoding='utf-8'))['audit']
        warnings = [issue for issue in audit['issues'] if not issue['hard'] and issue['code'] in labels]
    except (OSError, ValueError, TypeError, KeyError):
        return '成图审计报告不可用', []
    if not warnings:
        return '', []
    details, markers = [], []
    for domain in ('shore', 'cliff'):
        issues = [issue for issue in warnings if issue['code'].startswith(domain + '_')]
        if not issues:
            continue
        issue = max(issues, key=lambda item: item['actual'] - item['expected'])
        label, marker_label, unit = labels[issue['code']]
        length, limit, x, y = (issue[key] for key in ('actual', 'expected', 'x', 'y'))
        details.append(f'{label} {length}/{limit} {unit}（{x},{y}）')
        markers.append(f'{marker_label} {length}/{limit}:FFB443:{x},{y}')
    return ' · '.join([*details, f'共 {len(warnings)} 项轮廓提示']), markers


def run_batch(settings, seeds, workers, output, emit, stop, *, random_fields=(), build=True,
              render_mode='framework') -> list[MapResult]:
    if not isinstance(settings, MapSettings):
        raise TypeError('settings must be MapSettings')
    seeds = list(seeds)
    if not seeds or any(type(seed) is not int or not 0 <= seed <= 0xffffffff for seed in seeds):
        raise ValueError('seeds must be unsigned 32-bit integers')
    if type(workers) is not int or workers < 1:
        raise ValueError('workers must be a positive integer')
    if render_mode not in RENDER_MODES:
        raise ValueError(f'render_mode must be one of {", ".join(RENDER_MODES)}')
    random_fields = tuple(dict.fromkeys(random_fields))
    if any(name not in DENSITY_FIELDS for name in random_fields):
        raise ValueError('only densities and connectivity can be randomized')
    # Resolve each job before dispatch so its effective inputs are available
    # for replays, including jobs that are cancelled or fail before export.
    jobs = [
        (index, seed, replace(settings, **{name: secrets.randbelow(101) for name in random_fields})
         if random_fields else settings)
        for index, seed in enumerate(seeds)
    ]
    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    # mkdir is atomic and never reuses a previous run.
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
    for suffix in range(10000):
        batch = output / f'review-{stamp}-{suffix:04d}'
        try:
            batch.mkdir()
            break
        except FileExistsError:
            continue
    else:
        raise RuntimeError('could not allocate a batch directory')
    workers = min(workers, len(seeds))
    _json(batch / 'manifest.json', {
        'settings': asdict(settings), 'theater': 'temperate', 'seeds': seeds, 'workers': workers,
        'random_density_fields': random_fields, 'render_mode': render_mode,
        'jobs': [{'seed': seed, 'settings': asdict(inputs)} for _, seed, inputs in jobs],
    })
    emit(None, 'batch', str(batch))
    if build:
        emit(None, 'build', 'Building preview driver')
        with (batch / 'build.stdout.log').open('wb') as stdout, (batch / 'build.stderr.log').open('wb') as stderr:
            shell = shutil.which('pwsh.exe') or 'powershell.exe'
            # The native PowerShell installs have different module paths.
            build_env = os.environ.copy()
            build_env.pop('PSModulePath', None)
            cmd = [shell, '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File',
                   str(HERE / 'preview.ps1'), '-Build', '-NoRender']
            proc = subprocess.run(cmd, cwd=ROOT, env=build_env, stdout=stdout, stderr=stderr,
                                  creationflags=CREATE_NO_WINDOW)
        if proc.returncode:
            raise RuntimeError(f'Preview build failed (exit {proc.returncode}); see {batch}')
    if not EXE.is_file():
        raise FileNotFoundError(f'Preview driver not found: {EXE}')

    child_env = {**os.environ, 'PREVIEW_REPO_ROOT': str(ROOT)}
    # Keep the candidate and recovery decisions beside each generated map.
    child_env.setdefault('RMG_DIAG', '1')

    def child(args, folder, name):
        with (folder / f'{name}.stdout.log').open('wb') as stdout, (folder / f'{name}.stderr.log').open('wb') as stderr:
            proc = subprocess.Popen(args, cwd=folder, env=child_env, stdout=stdout, stderr=stderr,
                                    creationflags=CREATE_NO_WINDOW)
            while proc.poll() is None:
                if stop.wait(0.1):
                    proc.terminate()
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait()
                    break
            return proc.returncode

    def job(item):
        index, seed, settings = item
        folder = batch / f'{index + 1:04d}-seed-{seed}'
        folder.mkdir()
        state, image, map_file = (folder / ('map' + ext) for ext in ('.state', '.png', '.yrm'))
        generation_ms = None
        detail = ''
        status = 'failed'
        try:
            if stop.is_set():
                status, detail = 'cancelled', '已取消排队'
            else:
                emit(index, 'generate', f'Generating seed {seed}')
                args = [str(executable), '--out', str(folder), '--label', 'map', '--save-map',
                        '--seed', str(seed), '--width', str(settings.width), '--height', str(settings.height),
                        '--land', settings.land, '--theater', 'temperate', '--water', str(settings.water),
                        '--cliffs', str(settings.cliffs), '--connectivity', str(settings.connectivity),
                        '--veg', str(settings.vegetation), '--ore', str(settings.ore),
                        '--slopes', str(settings.slopes), '--roads', str(settings.roads),
                        '--highways', str(settings.highways), '--tech', str(int(settings.tech)),
                        '--players', str(settings.players), '--start-area', str(settings.starting_area)]
                started = time.monotonic()
                code = child(args, folder, 'generate')
                generation_ms = round((time.monotonic() - started) * 1000)
                log = (folder / 'generate.stdout.log').read_text(encoding='utf-8', errors='replace')
                match = re.search(r'generate_ms=(\d+)', log)
                if match:
                    generation_ms = int(match.group(1))
                rejected_state = folder / 'map-rejected.state'
                rejected_map = folder / 'map-rejected.yrm'
                rejected_audit = folder / 'map-rejected.audit.json'
                rejected = any(path.is_file() for path in (rejected_state, rejected_map, rejected_audit))
                render_state = rejected_state if rejected else state
                if rejected:
                    map_file = rejected_map
                if stop.is_set():
                    status, detail = 'cancelled', '已停止生成'
                else:
                    if rejected:
                        status = 'rejected'
                    generation_error = rejected or code != 0 or not state.is_file() or not map_file.is_file()
                    failure = next((line.partition(': ')[2] or line for line in log.splitlines()
                                    if line.startswith(('FAIL ', 'ERROR ', 'RESULT failed'))), f'生成退出码 {code}')
                    if render_state.is_file():
                        emit(index, 'render', 'Rendering rejected state' if rejected else 'Rendering map')
                        classification = folder / 'classification.json'
                        title = f'Seed {seed}  |  {settings.width}x{settings.height}  |  Water {settings.water}'
                        if rejected:
                            title = f'Rejected  |  {title}'
                        title += f'  |  {render_mode}'
                        render_cmd = [sys.executable, str(HERE / 'preview_render.py'), str(render_state),
                                      '--png', str(image), '--classification', str(classification),
                                      '--mode', render_mode,
                                      '--title', title, '--no-analysis', '--max-width', '2400', '--max-height', '1800']
                        if settings.players and not generation_error:
                            render_cmd.append('--show-start-areas')
                        notice, markers = ('', []) if generation_error else _contour_style_notice(folder / 'map.json')
                        for marker in markers:
                            render_cmd.extend(('--mark', marker))
                        render_code = child(render_cmd, folder, 'render')
                        if stop.is_set():
                            status, detail = 'cancelled', '已停止渲染'
                        elif generation_error:
                            detail = failure
                            if render_code or not image.is_file():
                                detail += ' · 渲染失败'
                        elif render_code or not image.is_file():
                            detail = f'渲染失败（退出码 {render_code}）'
                        elif json.loads(classification.read_text(encoding='utf-8'))['missing_assets']:
                            detail = '渲染缺少素材，请查看渲染日志。'
                        elif notice:
                            status, detail = 'warning', notice
                        else:
                            status, detail = 'done', '地图与渲染图已保存'
                    else:
                        detail = failure
        except Exception as exc:
            detail = f'{type(exc).__name__}: {exc}'
        result = MapResult(index, seed, folder, status, detail, image if image.is_file() else None,
                           generation_ms, map_file if map_file.is_file() else None, settings)
        _json(folder / 'result.json', {**asdict(result), 'theater': 'temperate', 'render_mode': render_mode, 'logs': {'generation_stdout': folder / 'generate.stdout.log', 'generation_stderr': folder / 'generate.stderr.log', 'render_stdout': folder / 'render.stdout.log', 'render_stderr': folder / 'render.stderr.log'}})
        emit(index, status, detail, result)
        return result

    # A review run pins one executable while another session can rebuild it.
    with tempfile.TemporaryDirectory(prefix='map-review-') as binaries:
        executable = Path(binaries) / EXE.name
        shutil.copy2(EXE, executable)
        with ThreadPoolExecutor(max_workers=workers) as pool:
            results = list(pool.map(job, jobs))
    _json(batch / 'results.json', [asdict(result) for result in results])
    return results
