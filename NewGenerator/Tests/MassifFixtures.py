"""Run the original river, ramp and opposing-bank geometry through a current standalone Release.

The original 0010 approach predates the 9966070 lake survey. Its source
revision is kept with the fixture, since the upper plateau had already
changed by 9966070. The public CLI is also run from the original seed. Its survey no longer produces these input
curves, so its output must not substitute for the fixed morphology checks.
"""
from functools import cache
from pathlib import Path
import hashlib
import shutil
import subprocess

from VerifyDryCliffs import require


CASES = {'tiered-river': '9966070', 'wet-massif': '9966070', 'river': '9966070',
         'ramp-approach': '2fa6716'}
TESTS = Path(__file__).resolve().parent


@cache
def executable(out, cli, finalized=False):
    from VerifyPathCurves import instrumented_cli
    build = cli.resolve()
    if not (build.parent / 'obj/Main.obj').is_file():
        build = TESTS.parents[1] / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe'
        require(build.is_file() and cli.read_bytes() == build.read_bytes(),
                'use the current Win32 Release build and its matching objects')
    source = """#define PlanWaterGuides FrozenWater
#define PlanDryGuides FrozenRelief
#define PlanLakeIslands FrozenLakes
#define PlanWaterfalls FrozenFalls
"""
    if finalized:
        # Feed the directed curves already shaped by the historical planner.
        # Reapplying today's style edits would change the survey under test.
        main = (TESTS.parent / 'Main.cpp').read_text(encoding='utf-8-sig')
        anchor = 'const auto finalizeGuides=[&] {'
        require(main.count(anchor) == 1, 'missing boundary to inject final guides')
        before, after = main.split(anchor)
        body, end, rest = after.partition('\n    };')
        require(end and 'SaveContours(settings.stages/"guides.txt",contours)' in body,
                'could not isolate shaping from ramp planning')
        source += before + anchor + """
        if (snapshots) SaveContours(settings.stages/"guides.txt",contours);
        record("finalize-guides");""" + end + rest
    else:
        source += '#include "Main.cpp"\n'
    folder = 'build-frozen-ramps' if finalized else 'build-massif'
    return instrumented_cli(out / folder, build, 'Main.cpp', source,
                            replacements={Path('FrozenMassif.cpp'): '#include "Tests/FrozenMassif.cpp"\n'})


def replay(name, out, command, directory):
    directory = directory.resolve()
    guide = TESTS / 'Fixtures' / f'{name}-{CASES[name]}.curves'
    version, revision, _ = guide.read_text(encoding='ascii').split(maxsplit=2)
    require(revision == CASES[name], 'wrong frozen revision')
    generator = executable(out, command[0], version == 'FINAL-RIMS-1')
    shutil.copyfile(guide, directory / 'source.curves')
    args = [a.resolve() if isinstance(a, Path) else a for a in command[1:]]
    generated = subprocess.run([generator, *args, '--out', directory / 'map.yrm', '--stages', directory],
                          cwd=directory, encoding='utf-8', errors='replace',
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if not generated.returncode and version == 'FINAL-RIMS-1':
        # Compare against 2fa6716 immediately before PlanRamps. Only the
        # directed contours are loaded. The area/height queries are rebuilt.
        digests = {'ramp-layout-contours.txt': '8c1dffc7e0fb58007e207e24d7c10d8f0aad5b9623b48f4db2d4e294904d7d5c',
                   'ramp-layout.state': '2dcc22373383c98444496693c3a9718e8586e443a8566214772285e57c28150f'}
        for filename, expected in digests.items():
            payload = (directory / filename).read_bytes().replace(b'\r\n', b'\n')
            require(hashlib.sha256(payload).hexdigest() == expected, f'changed ramp input {filename}')
    return generated
