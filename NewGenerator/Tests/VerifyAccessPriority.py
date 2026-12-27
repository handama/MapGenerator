"""Test the actual ramp survey on families of inhabited ledges with optional upper exits."""
import argparse
from pathlib import Path
import subprocess

from VerifyPathCurves import instrumented_cli

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    src = Path(__file__).resolve().parents[1]
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--ini', type=Path, default=src.parent / '相关INI/temperatmd.ini')
    parser.add_argument('--tiles', type=Path, default=src.parents[1] / 'Release/MapGenerator-master/Tile资源/温和')
    args = parser.parse_args()
    cli = src.parent / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe'
    source = (src / 'Tests/AccessPriorityCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'descents', cli, 'Main.cpp', source)
    subprocess.run([test, args.ini, args.tiles], check=True)
    families = (src / 'Tests/GradeFamilyCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'families', cli, 'Main.cpp', families)
    subprocess.run([test, args.ini, args.tiles], check=True)
    widths = (src / 'Tests/GradeAccessBoundCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'widths', cli, 'Main.cpp', widths, replacements={Path('RampPlan.cpp'): ''})
    subprocess.run([test], check=True)
    cropped = (src / 'Tests/CroppedAccessCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'cropped', cli, 'Main.cpp', cropped, replacements={Path('RampPlan.cpp'): ''})
    subprocess.run([test, args.ini, args.tiles], check=True)
    projected = (src / 'Tests/ProjectedRampCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'projected', cli, 'Main.cpp', projected, replacements={Path('RampPlan.cpp'): ''})
    subprocess.run([test, args.ini, args.tiles], check=True)
    frame = (src / 'Tests/FrameContactCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'frame', cli, 'Main.cpp', frame)
    subprocess.run([test], check=True)
    shelves = (src / 'Tests/FrameLandingCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'lips', cli, 'Main.cpp', shelves, replacements={Path('HeightField.cpp'): ''})
    subprocess.run([test], check=True)
    orbits = (src / 'Tests/StartOrbitCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'orbits', cli, 'Main.cpp', orbits,
                            replacements={Path('StartingAreas.cpp'): ''})
    subprocess.run([test], check=True)

    visibility = (src / 'Tests/SurfaceVisibilityCases.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'visibility', cli, 'Main.cpp', visibility,
                            replacements={Path('TerrainRules/OrdinarySurface.cpp'): ''})
    subprocess.run([test, args.ini, args.tiles], check=True)
