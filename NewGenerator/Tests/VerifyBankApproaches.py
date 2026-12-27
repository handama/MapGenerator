"""Check reserved landings, bridge journeys and paired terraces in synthetic local layouts."""
import argparse
from pathlib import Path
import subprocess

from VerifyPathCurves import instrumented_cli


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('cli', 'out', 'theater', 'tiles'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    tests = Path(__file__).resolve().parent
    for case, unit in [('ProjectedReturnCases', 'CurveConnections.cpp'),
                       ('CorridorSurveyCases', 'RoadLayout.cpp'),
                       ('PortFloorCases', 'RampPlan.cpp'),
                       ('PairedFlankCases', 'RegionalPlan.cpp')]:
        folder = args.out / case
        main = (tests / (case + '.cpp')).read_text(encoding='utf-8-sig')
        # Each case includes its production translation unit directly.
        # Keep the other Release objects, omitting the duplicate unit.
        exe = instrumented_cli(folder, args.cli, 'Main.cpp', main, replacements={Path(unit): ''})
        inputs = {'PairedFlankCases': [folder / 'flanks.tsv'], 'ProjectedReturnCases': []}.get(
            case, [args.theater, args.tiles])
        subprocess.run([exe, *inputs], check=True)


if __name__ == '__main__':
    main()
