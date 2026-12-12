"""Build and run grid-only contour edits independently of the generation entry point."""
import argparse
import subprocess
from pathlib import Path

from VerifyCurveArchitecture import compiler_environment


def run(out):
    compiler, env = compiler_environment()
    root = Path(__file__).resolve().parents[1]
    out.mkdir(parents=True, exist_ok=True)
    sources = ['Tests/CurveAvoidance', 'HeightField', 'ContourEdit', 'MapFile', 'WaterBridgePlan',
               'RampPlan', 'CurveConnections', 'TerrainRules/CliffRules', 'TerrainRules/RampGeometry',
               'TerrainRules/BoundaryRules', 'TerrainRules/WalkConnectivity']
    subprocess.run([compiler, '/nologo', '/std:c++20', '/utf-8', '/permissive-', '/EHsc',
                    '/O2', '/MP', '/MD', '/I' + str(root),
                    *(root / (file + '.cpp') for file in sources),
                    '/Fe:CurveAvoidance.exe', '/link', '/OPT:REF'], cwd=out, env=env, check=True)
    subprocess.run([out / 'CurveAvoidance.exe'], cwd=out, check=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    run(parser.parse_args().out.resolve())
