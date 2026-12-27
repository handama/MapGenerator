"""Exercise the production symmetry draw and seat planner without paving a map."""
from pathlib import Path
import subprocess

from VerifyPathCurves import instrumented_cli


if __name__ == '__main__':
    root = Path(__file__).resolve().parents[1]
    build = root.parent / 'Release/NewGenerator/Win32/Release'
    source = (root / 'Tests/CompositionSymmetry.cpp').read_text(encoding='utf-8')
    exe = instrumented_cli(build / 'composition-test', build / 'NewGeneratorCli.exe', 'Main.cpp', source)
    subprocess.run([exe], check=True)
