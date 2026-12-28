"""Check grouped island approaches with actual banks, relay land and endpoint permutations."""
import argparse
from pathlib import Path
import subprocess

from VerifyPathCurves import instrumented_cli


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    src = Path(__file__).resolve().parents[1]
    cli = src.parent / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe'
    source = (src / 'Tests/BankTopologyCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out, cli, 'Main.cpp', source)
    subprocess.run([test], check=True)
    for unit, folder in [('LandingInlet', 'inlets'), ('CrossingForest', 'forests'),
                         ('BankTrip', 'trips'), ('RiverBudget', 'river-budget')]:
        case = (src / 'Tests' / f'{unit}Cases.cpp').read_text(encoding='utf-8-sig')
        implementation = 'RiverCourse.cpp' if unit == 'RiverBudget' else 'BankLinks.cpp'
        test = instrumented_cli(args.out / folder, cli, 'Main.cpp', case, replacements={Path(implementation): ''})
        subprocess.run([test], check=True)
