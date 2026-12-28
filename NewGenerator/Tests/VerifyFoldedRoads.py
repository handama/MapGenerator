"""Pave generated ordered guides with real highway stops and native terrain rules."""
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
    source = (tests.parent / 'PathCurve.cpp').read_text(encoding='utf-8-sig')
    # The ordinary request file specifies terminals only. Supply the
    # synthetic planned stations here, preserving the socket reader,
    # fixture declarations, paving entry, budget and all commit checks.
    marker = 'result.guide_=OpenGuide(result.Entry(),result.Exit());'
    if source.count(marker) != 1:
        raise RuntimeError('path demand reader changed')
    source = source.replace(marker, '''
    std::ifstream guide(std::get<std::filesystem::path>(demand.source).parent_path()/"guide.txt");
    Point p{};
    while (guide>>p.x>>p.y) result.guide_.push_back(p);
    if (result.guide_.empty() || result.guide_.front()!=result.Entry().cell ||
        result.guide_.back()!=result.Exit().cell) throw std::logic_error("invalid synthetic guide");
    ''')
    main = (tests / 'FoldedRoadCases.cpp').read_text(encoding='utf-8-sig')
    exe = instrumented_cli(args.out, args.cli, 'Main.cpp', main,
                           replacements={Path('PathCurve.cpp'): source})
    subprocess.run([exe, args.theater, args.tiles, args.out / 'cases'], check=True)

    # Use the original demand reader for the L-shaped runs. These cases
    # exercise both sides of the hand-off from shore paving to roads.
    elbows = args.out / 'elbows'
    main = (tests / 'RoadShoulderCases.cpp').read_text(encoding='utf-8-sig')
    exe = instrumented_cli(elbows, args.cli, 'Main.cpp', main,
                           replacements={Path('ContourSolver.cpp'): ''})
    subprocess.run([exe, args.theater, args.tiles, elbows / 'cases'], check=True)


if __name__ == '__main__':
    main()
