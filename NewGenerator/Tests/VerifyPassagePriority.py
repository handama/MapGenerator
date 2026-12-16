"""Cross a cliff between two meetings without prescribing an insertion or a joint."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import require, write_fixture
from VerifyPathCurves import check_published, run_demands
from VerifyWater import table


def verify(args, layout, trail, reverse):
    key = layout + '/' + ('trail' if trail else 'road') + ('-reverse' if reverse else '')
    folder = args.out / key
    folder.mkdir(parents=True)
    initial = folder / 'initial.txt'
    wide = layout == 'wide'
    size = 150 if wide else 84
    bounds = (23, 273, 150, 171) if wide else (43, 124, 84, 125)
    left, right, crest, back = bounds
    write_fixture(initial, size, size, lambda x, y: 4 if left <= x <= right and crest <= y <= back else 0)
    ends = [(149, 116, 2, 0), (149, 164, 0, 4)] if wide else [(83, 53, 2, 0), (83, 111, 0, 4)]
    if reverse:
        ends.reverse()
    stops = [('stop', 0, 'orchard'), ('stop', 1, 'market')]

    def across(y, level, dirt):
        x0, x1 = (40, 258) if wide else (56, 109)
        if layout == 'long' and not level:
            x0, x1 = 14, 153
        return dirt, [(x0, y, 2 if dirt else 1, level), (x1, y, 6 if dirt else 3, level), *stops]

    extra = [across(crest - 4, 0, False), across(crest + 4 + int(trail), 4, trail)]
    d, command, result = run_demands(args, key + '/route', ends, size, heightfield=initial,
                                     extra=extra, constraints=stops)
    (d / 'generate.log').write_text(result.stdout, encoding='utf8')
    require(result.returncode == 0, result.stdout)
    seated = table(d / 'seated-path-junctions.tsv')
    reserved = table(d / 'junction-reservations.tsv')
    stamp = lambda row: (row['node'], row['x'], row['y'], row['level'])
    require({stamp(r) for r in seated} == {stamp(r) for r in reserved if r['role'] == 'body'},
            'initial junction reservation differs from the native body')
    require(all(seated == table(d / (prefix + 'path-junctions.tsv'))
                for prefix in ('planned-', 'attached-', 'confirmed-', '')),
            'a ramp or later service changed the original junction')
    require(len({(r['node'], r['port']) for r in table(d / 'seated-path-mouths.tsv')}) == 8,
            'the two initial junctions did not own four independent mouths each')
    occupied_levels = state(d / 'after-junctions.state')
    require(all(occupied_levels[int(r['x']), int(r['y'])][2] == int(r['level']) for r in reserved),
            'the edited area differs from the junction or landing elevation')
    require((d / 'required-ramps.txt').read_bytes() == (d / 'projected-ramps.txt').read_bytes(),
            'junction split moved the already planned ramp')
    hits = table(d / 'required-intersections.tsv')
    cuts = table(d / 'path-bindings.tsv')
    require(len(hits) == len(cuts) == 1 and all(hits[0][k] == cuts[0][k] for k in ('edge', 'contour')),
            'changed the original crossing')
    occupied = {(i['x'], i['y']) for i in table(d / 'fixed-before-links.tsv') if i['kind'] == 'ramp'}
    junctions = table(d / 'planned-path-junctions.tsv')
    require(occupied and len({i['node'] for i in junctions}) == 2 and
            occupied.isdisjoint((i['x'], i['y']) for i in junctions), 'junction occupied a fixed seat')
    for stage in ('road-plan', 'plan-road-links', 'path-clearance', 'confirm-path'):
        require(all(not tile and not slope for tile, _, _, slope in state(d / (stage + '-unfilled.state')).values()),
                'premature terrain write at ' + stage)
    order = [i['stage'] for i in table(d / 'pipeline.tsv') if i['status'] == 'done']
    steps = ('road-plan', 'path-clearance', 'confirm-structure', 'stage-key-terrain', 'solve-contours',
             'commit-structure', 'pave-roads', 'readback-yrm', 'publish-yrm')
    require(sorted(steps, key=order.index) == list(steps), 'unexpected pipeline')
    check_published(args, d, command, result)
    print('PASS', key, 'original fixed cut, two separate junctions, readback and repeat', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('cli', 'tiles', 'ini', 'checker', 'out'):
        parser.add_argument('--' + field, type=Path, required=True)
    parser.add_argument('--case', choices=('short', 'wide', 'long'), action='append')
    args = parser.parse_args()
    failed = []
    for layout in args.case or ('short', 'wide', 'long'):
        for trail in (False, True):
            for reverse in (False, True):
                try:
                    verify(args, layout, trail, reverse)
                except RuntimeError as error:
                    print('FAIL', layout, trail, reverse, error, flush=True)
                    failed.append((layout, trail, reverse))
    require(not failed, f'failed layouts {failed}')
