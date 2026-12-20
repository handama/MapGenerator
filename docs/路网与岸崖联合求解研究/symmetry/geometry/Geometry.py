import argparse
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = Path.cwd().resolve()
CLI = ROOT / "Release" / "NewGenerator" / "Win32" / "Release" / "NewGeneratorCli.exe"


def compile_probe(name: str, output: Path) -> Path:
    sys.path.insert(0, str(ROOT / "NewGenerator" / "Tests"))
    from VerifyPathCurves import instrumented_cli

    source = (HERE / f"{name}.cpp").read_text(encoding="utf-8-sig")
    return instrumented_cli(output / f"{name}_build", CLI, "Main.cpp", source)


def run_probe(name: str, output: Path, *args: Path) -> str:
    executable = compile_probe(name, output)
    result = subprocess.run(
        [str(executable), *map(str, args)],
        cwd=output,
        text=True,
        capture_output=True,
        check=False,
    )
    (output / f"{name}.stdout.txt").write_text(result.stdout, encoding="utf-8")
    (output / f"{name}.stderr.txt").write_text(result.stderr, encoding="utf-8")
    if result.returncode:
        raise RuntimeError(f"{name} failed ({result.returncode}): {result.stderr}")
    return result.stdout


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Build and run isolated M/V/R symmetry geometry probes."
    )
    parser.add_argument(
        "--out", required=True, type=Path, help="new, non-existing evidence directory"
    )
    args = parser.parse_args()
    output = args.out.resolve()
    portqa = (ROOT / "Release" / "PortQA").resolve()
    if output == portqa or not output.is_relative_to(portqa):
        parser.error("--out must be a new directory under Release/PortQA")
    if output.exists():
        parser.error(f"--out already exists; evidence is never overwritten: {output}")
    output.mkdir(parents=True)
    for source in (
        "probe.cpp",
        "projection.cpp",
        "arrangement.cpp",
        "walking.cpp",
        "Geometry.py",
        "Native.py",
    ):
        shutil.copy2(HERE / source, output / source)

    native = run_probe(
        "probe",
        output,
        ROOT / "相关INI" / "temperatmd.ini",
        ROOT.parent / "Release" / "MapGenerator-master" / "Tile资源" / "温和",
    )
    (output / "native.txt").write_text(native, encoding="utf-8")
    projection = run_probe("projection", output)
    arrangement = run_probe("arrangement", output)
    walking = run_probe("walking", output)
    for name, data in [
        ("projection", projection),
        ("arrangement", arrangement),
        ("walking", walking),
    ]:
        (output / f"{name}.tsv").write_text(data, encoding="utf-8")

    audit_dir = output / "native_audit"
    audit_dir.mkdir()
    shutil.copy2(output / "native.txt", audit_dir / "native.txt")
    shutil.copy2(HERE / "Native.py", audit_dir / "Native.py")
    subprocess.run([sys.executable, str(audit_dir / "Native.py")], cwd=ROOT, check=True)
    shutil.copy2(audit_dir / "summary.tsv", output / "summary.tsv")
    shutil.copy2(audit_dir / "matches.tsv", output / "matches.tsv")
    print(f"PASS: all four probes completed; evidence: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
