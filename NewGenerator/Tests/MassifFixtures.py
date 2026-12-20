"""Run the original opposing-bank geometry through a current standalone Release.

The fixture is captured after the lake islands of 9966070. The public CLI is
also run from the original seed. Its survey no longer produces these input
curves, so its output must not substitute for the fixed morphology checks.
"""
from functools import cache
from pathlib import Path
import shutil
import subprocess

from VerifyDryCliffs import require


CASES = {'tiered-river', 'wet-massif'}
TESTS = Path(__file__).resolve().parent


@cache
def executable(out, cli):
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
#include "Main.cpp"
"""
    return instrumented_cli(out / 'build-massif', build, 'Main.cpp', source,
                            replacements={Path('FrozenMassif.cpp'): '#include "Tests/FrozenMassif.cpp"\n'})


def replay(name, out, command, directory):
    generator = executable(out, command[0])
    directory = directory.resolve()
    shutil.copyfile(TESTS / 'Fixtures' / f'{name}-9966070.curves', directory / 'source.curves')
    args = [a.resolve() if isinstance(a, Path) else a for a in command[1:]]
    return subprocess.run([generator, *args, '--out', directory / 'map.yrm', '--stages', directory],
                          cwd=directory, encoding='utf-8', errors='replace',
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
