"""Check compact water bodies, registered shores, projected ramps and protected landing planes."""
import argparse
from pathlib import Path
import subprocess
import sys

from VerifyPathCurves import instrumented_cli


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    src = Path(__file__).resolve().parents[1]
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--ini', type=Path, default=src.parent / '相关INI/temperatmd.ini')
    parser.add_argument('--tiles', type=Path, default=src.parents[1] / 'Release/MapGenerator-master/Tile资源/温和')
    args = parser.parse_args()
    cli = src.parent / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe'
    for case, unit, catalog in (
            ('CompactPool', 'HeightField', False),
            ('ValleyFront', 'HeightField', False),
            ('ChannelShelf', None, False),
            ('BankCap', None, False),
            ('BankOpening', None, False),
            ('IslandOrbit', 'RegionalPlan', False),
            ('FrameClearance', None, False),
            ('FrameBank', 'WaterPlan', False),
            ('FoldedBank', 'JunctionPlan', False),
            ('ReachShoulder', 'JunctionPlan', False),
            ('PairedContact', None, True),
            ('SplitReturn', None, False),
            ('ShoreSetback', None, True),
            ('CorridorSurvey', 'RoadLayout', True),
            ('DeckAccess', 'TrailLayout', True),
            ('WideReach', 'BankLinks', False),
            ('MainlandLanding', None, True),
            ('FrameDivision', None, False),
            ('FreeRim', 'ContourSolver', True),
            ('FreeRoadEnd', 'ContourSolver', True),
            ('FacePocket', 'TerrainRules/BoundaryWindows', False),
            ('ReturningCrossing', 'ContourSolver', True),
            ('CrossingOrder', 'ContourSolver', True),
            ('LandingShadow', None, True),
            ('GradeBank', 'TerrainRules/RampGeometry', False),
            ('GradePassage', 'RampPlan', False),
            ('ProjectedRamp', 'RampPlan', True),
            ('LandingPlane', 'ContourSolver', True)):
        source = (src / 'Tests' / f'{case}Cases.cpp').read_text(encoding='utf-8-sig')
        # When the fixture includes a private implementation, omit its production object.
        replace = {Path(unit + '.cpp'): ''} if unit else None
        test = instrumented_cli(args.out / case, cli, 'Main.cpp', source, replacements=replace)
        subprocess.run([test, args.ini, args.tiles] if catalog else [test], check=True)
    subprocess.run([sys.executable, '-B', src / 'Tests/VerifyFrameFragments.py'], check=True)
