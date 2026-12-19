"""Replay the real port domains independently of changes to guide generation."""
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory
from zipfile import ZipFile

from VerifyCurveArchitecture import compiler_environment


def main():
    src = Path(__file__).resolve().parents[1]
    archive = src.parent / 'docs/路网与岸崖联合求解研究/evidence/port-windows.zip'
    with ZipFile(archive) as data:
        names = sorted((n for n in data.namelist() if n.startswith('seats-')),
                       key=lambda n: int(Path(n).stem.split('-')[1]))
        expected = data.read('expected.txt').splitlines()
        if not names or len(names) != len(expected):
            raise ValueError('Incomplete port window fixture')
        body = b'\n'.join(data.read(name) for name in names)
    compiler, env = compiler_environment()
    with TemporaryDirectory() as tmp:
        exe = Path(tmp) / 'ApproachWindows.exe'
        run([compiler, '/nologo', '/std:c++20', '/utf-8', '/permissive-', '/EHsc', '/MD',
             '/O2', '/DNDEBUG', '/I' + str(src), src / 'Tests/ApproachWindows.cpp',
             src / 'ApproachSupports.cpp', '/Fe:' + str(exe)], cwd=tmp, env=env, check=True)
        actual = run([exe], input=body, capture_output=True, check=True).stdout.splitlines()
    if len(actual) != len(expected):
        raise AssertionError(f'{len(actual)} windows returned for {len(expected)} inputs')
    for name, reference, result in zip(names, expected, actual):
        if result.split() != reference.split():
            raise AssertionError(f'{name} no longer matches the exhaustive support masks')
    print(f'PASS {len(names)} frozen approach windows matched independent enumeration')


if __name__ == '__main__':
    main()
