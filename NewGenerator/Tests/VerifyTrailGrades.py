"""Replay the user's stepped shelf and the original 0003 tread with Win32 Release."""

import argparse
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from VerifyCurveArchitecture import compiler_environment


def main():
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--obj', type=Path, default=root.parent / 'Release/NewGenerator/Win32/Release/obj')
    args = parser.parse_args()
    build, out = args.obj.resolve(), args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    compiler, env = compiler_environment(build)
    project = ET.parse(root / 'NewGenerator.vcxproj')
    objects = [build / (Path(node.attrib['Include']).stem + '.obj')
               for node in project.findall('.//{*}ClCompile')
               if 'Include' in node.attrib and node.attrib['Include'] != 'Main.cpp']
    exe = out / 'TrailGrades.exe'
    subprocess.run([compiler, '/nologo', '/std:c++20', '/utf-8', '/permissive-', '/EHsc', '/MD', '/O2',
                    '/DNDEBUG', '/I' + str(root), root / 'Tests/TrailGrades.cpp', *objects, '/Fe:' + str(exe)],
                   check=True, cwd=out, env=env)
    subprocess.run([exe, args.ini.resolve(), args.tiles.resolve(), root / 'Tests/Fixtures'],
                   check=True, cwd=out, env=env)


if __name__ == '__main__':
    main()
