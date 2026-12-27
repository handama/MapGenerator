"""Build and run grid-only contour edits independently of the generation entry point."""
import argparse
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

from VerifyCurveArchitecture import compiler_environment


def run(out):
    compiler, env = compiler_environment()
    root = Path(__file__).resolve().parents[1]
    out.mkdir(parents=True, exist_ok=True)
    # Keep the stand-alone tests independent of Main and any stale
    # Release objects. Use the same implementation units as the CLI.
    project = ET.parse(root / 'NewGenerator.vcxproj')
    sources = [root / node.attrib['Include'] for node in project.findall('.//{*}ClCompile[@Include]')
               if node.attrib['Include'] != 'Main.cpp']
    objects = [out / (source.stem + '.obj') for source in sources]
    flags = [compiler, '/nologo', '/std:c++20', '/utf-8', '/permissive-', '/EHsc',
             '/O2', '/MD', '/I' + str(root)]
    subprocess.run([*flags, '/MP', '/c', *sources], cwd=out, env=env, check=True)
    for case in ('CurveAvoidance', 'CurveInsertions', 'OverlappingGuideCases'):
        exe = out / (case + '.exe')
        subprocess.run([*flags, root / 'Tests' / (case + '.cpp'), *objects,
                        '/Fe:' + str(exe), '/link', '/OPT:REF'], cwd=out, env=env, check=True)
        subprocess.run([exe], cwd=out, check=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    run(parser.parse_args().out.resolve())
