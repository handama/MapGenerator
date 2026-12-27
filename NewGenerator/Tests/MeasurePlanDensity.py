"""Measure confirmed plan previews in native cell units, without running generation."""
import argparse
import csv
from pathlib import Path
import sys

import numpy as np
from scipy import ndimage

from VerifyFinishing import rows
from VerifyPlannedSeats import preview_levels
from CliffFragments import fragments


def relief_frequency(grid):
    """Unsigned cliff transitions. Shorelines and the frame do not earn credit."""
    dry = grid >= 0
    edge = np.zeros_like(dry)
    changes = pairs = twice = windows = 0
    for g, mask in ((grid, edge), (grid.T, edge.T)):
        valid = (g[:, :-12] >= 0) & (g[:, 12:] >= 0)
        pairs += int(valid.sum())
        changes += int((valid & (abs(g[:, :-12]-g[:, 12:]) >= 3)).sum())
        a, b = g[:, :-1], g[:, 1:]
        steep = (a >= 0) & (b >= 0) & (abs(a-b) >= 3)
        mask[:, :-1] |= steep
        mask[:, 1:] |= steep
        # Two different walls on a continuous dry transect. A narrow
        # wrinkle or the two sides of a lake cannot satisfy this test.
        k = np.arange(steep.shape[1])
        first = np.minimum.accumulate(np.where(steep, k, len(g))[:, ::-1], axis=1)[:, ::-1]
        last = np.maximum.accumulate(np.where(steep, k, -len(g)), axis=1)
        valid = ndimage.minimum_filter1d(g, 25, axis=1)[:, 12:-12] >= 0
        windows += int(valid.sum())
        twice += int(((last[:, 23:]-first[:, :-23] >= 5) & valid).sum())
    far = dry & (ndimage.distance_transform_edt(~edge) > 12) if edge.any() else dry
    return dict(change12=round(100*changes/pairs, 2) if pairs else None,
                cliff_twice24=round(100*twice/windows, 2) if windows else None,
                cliff_open12=round(100*int(far.sum())/int(dry.sum()), 2))


def repeated_walls(grid):
    """Share of dry cells in regularly alternating 4-wall runs on either native axis.

    Count a run only if each gap is 5..16 cells and the widest gap is
    at most 1.5 times the narrowest. A valley cut once is not a repeat.
    """
    hit = np.zeros(grid.shape, dtype=bool)
    folded = np.zeros_like(hit)
    for g, mask, same in ((grid, hit, folded), (grid.T, hit.T, folded.T)):
        regions = {}
        a, b = g[:, :-1], g[:, 1:]
        delta = b-a
        y, x = np.nonzero((a >= 0) & (b >= 0) & (abs(delta) >= 3))
        if x.size < 4:
            continue
        gaps = np.lib.stride_tricks.sliding_window_view(np.diff(x), 3)
        lo, hi = gaps.min(1), gaps.max(1)
        signs = np.sign(delta[y, x])
        turns = signs[:-1] != signs[1:]
        valid = ((y[3:] == y[:-3]) & (lo >= 5) & (hi <= 16) & (2*hi <= 3*lo) &
                 turns[:-2] & turns[1:-1] & turns[2:])
        for i in np.flatnonzero(valid):
            segment = slice(x[i], x[i+3]+2)
            row = y[i]
            if (g[row, segment] < 0).any():
                continue
            mask[row, segment] = True
            # Adjacent islands can repeat at a regular distance without
            # folding one cliff. Check both sides at a common elevation.
            walls = x[i:i+4]
            low = walls + (signs[i:i+4] < 0)
            high = walls + (signs[i:i+4] > 0)
            z = g[row, high].min()
            if g[row, low].max() >= z:
                continue
            if z not in regions:
                regions[z] = (ndimage.label((g >= 0) & (g < z))[0], ndimage.label(g >= z)[0])
            lower, upper = regions[z]
            if np.ptp(lower[row, low]) == 0 and np.ptp(upper[row, high]) == 0:
                same[row, segment] = True
    area = max(1, int((grid >= 0).sum()))
    return dict(repeat_pct=round(100*int(hit.sum())/area, 2),
                fold_pct=round(100*int(folded.sum())/area, 2))


def frame_runs(path, w, h):
    """Longest axis-aligned screen runs in the outer 32 projected steps."""
    if not path.exists():
        return dict(frame_parallel=None, frame_normal=None)
    best = [0, 0]
    lines = []
    for row in path.read_text().splitlines():
        if row.startswith('contour'):
            lines.append((int(row.split()[3]), []))
        elif row.strip():
            x, y, d = map(int, row.split())
            dx, dy = ((0, -1), (1, 0), (0, 1), (-1, 0))[d]
            # Project edge midpoints. An axis-aligned wall alternates
            # its native steps but advances one screen unit each time.
            lines[-1][1].append((x-y+(dx-dy)*.5, x+y+1-w-h+(dx+dy)*.5))
    for closed, points in lines:
        for axis in (0, 1):
            for side, span in enumerate((w, h)):
                last = None
                run = 0
                for q in points * (1+closed):
                    if span-abs(q[side]) > 32:
                        run = 0
                    elif run and q[axis] == last[axis] and abs(q[1-axis]-last[1-axis]) == 1:
                        run += 1
                    else:
                        run = 1
                    last = q
                    kind = int(axis != side)
                    best[kind] = max(best[kind], min(run, len(points)))
    return dict(frame_parallel=best[0], frame_normal=best[1])


def measure(case):
    stages = case / 'stages'
    meta, = rows(stages, 'plan-domain') or rows(stages, 'composition')
    w, h = int(meta['width']), int(meta['height'])
    # Same projected LocalSize sample as StudySymmetricMaps.read_cells.
    grid = np.full((w+h+3, w+h+3), -2, dtype=np.int16)
    for (x, y), z in preview_levels(case / 'map.plan.svg').items():
        top = w + 10 + max(z, 0)
        if abs(x-y) < w-6 and top < x+y <= top+2*(h-11)+2:
            grid[y, x] = max(-1, z)
    dry = grid >= 0
    area = int(dry.sum())
    if not area:
        raise ValueError(f'{case} lacks dry cells')
    edge = np.zeros_like(dry)
    cliffs = shores = changes = windows = 0
    for g, mask in [(grid, edge), (grid.T, edge.T)]:
        a, b = g[:, :-1], g[:, 1:]
        steep = (a >= 0) & (b >= 0) & (abs(a-b) >= 3)
        shore = ((a == -1) & (b >= 0)) | ((b == -1) & (a >= 0))
        cliffs += int(steep.sum())
        shores += int(shore.sum())
        boundary = steep | shore
        mask[:, :-1] |= boundary
        mask[:, 1:] |= boundary
        # Two events at least five steps apart in a 24-step transect.
        k = np.arange(boundary.shape[1])
        first = np.minimum.accumulate(np.where(boundary, k, len(g))[:, ::-1], axis=1)[:, ::-1]
        last = np.maximum.accumulate(np.where(boundary, k, -len(g)), axis=1)
        valid = ((g[:, :-24] >= 0) & (g[:, 24:] >= 0) &
                 (ndimage.minimum_filter1d(g, 25, axis=1)[:, 12:-12] >= -1))
        windows += int(valid.sum())
        changes += int(((last[:, 23:]-first[:, :-23] >= 5) & valid).sum())
    far = dry & (ndimage.distance_transform_edt(~edge) > 12) if edge.any() else dry
    return dict(case=str(case), dry=area, cliff_1k=round(1000*cliffs/area, 2),
                total_1k=round(1000*(cliffs+shores)/int((grid >= -1).sum()), 2),
                twice24=round(100*changes/windows, 2) if windows else None,
                open12=round(100*int(far.sum())/area, 2), **fragments(grid),
                **repeated_walls(grid), **relief_frequency(grid), **frame_runs(stages / 'confirmed-contours.txt', w, h))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='+', type=Path)
    records = [measure(case) for case in parser.parse_args().cases]
    writer = csv.DictWriter(sys.stdout, fieldnames=records[0], lineterminator="\n")
    writer.writeheader()
    writer.writerows(records)
