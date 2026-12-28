"""Run independent model families against the project's Win32 Release objects."""
import argparse
from pathlib import Path
import re
import subprocess
from VerifyPathCurves import instrumented_cli

SRC = Path(__file__).resolve().parents[1]
FAMILIES = ('ConstrainedArc', 'ContactOrder', 'SideArm', 'FramePeer', 'GradeFamily', 'SpringFamily', 'LongBank', 'FrozenBank', 'Shoulder', 'MainlandLanding', 'EndpointFamily')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--cli', type=Path, default=SRC.parent / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe')
    parser.add_argument('--ini', type=Path, default=SRC.parent / '相关INI/temperatmd.ini')
    parser.add_argument('--tiles', type=Path, default=SRC.parents[1] / 'Release/MapGenerator-master/Tile资源/温和')
    parser.add_argument('--cases', choices=FAMILIES, nargs='+', default=FAMILIES)
    args = parser.parse_args()
    failures = []
    for name in args.cases:
        folder = args.out.resolve() / name
        source = (SRC / 'Tests' / (name+'Cases.cpp')).read_text(encoding='utf-8-sig')
        replaced = {Path(s): '' for s in re.findall(r'#include "([^"]+\.cpp)"', source) if (SRC / s).parent == SRC}
        exe = instrumented_cli(folder, args.cli, 'Main.cpp', source, replacements=replaced)
        command = [exe]
        if name == 'FrozenBank':
            command.append(SRC / 'Tests/Fixtures/FrozenBank.txt')
        if name in ('ContactOrder', 'SideArm', 'GradeFamily', 'ConstrainedArc', 'MainlandLanding', 'EndpointFamily'):
            command.extend([args.ini.resolve(), args.tiles.resolve()])
        if name in ('ContactOrder', 'SideArm'):
            command.append(folder / 'inputs')
        report = folder / 'cases.log'
        with report.open('wb') as stream:
            result = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT)
        lines = report.read_text(encoding='utf-8', errors='replace').splitlines()
        print(name, result.returncode, lines[-1] if lines else 'no output', report, flush=True)
        if result.returncode:
            failures.append(name)
    if failures:
        raise SystemExit('Failed families: ' + ', '.join(failures))


if __name__ == '__main__':
    main()
