"""Render a map with captured FA2sp state and compare decoded RGB pixels."""

import argparse
import json
from pathlib import Path
import subprocess

from PIL import Image, ImageChops


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("state", type=Path)
    parser.add_argument("--game-root", type=Path, required=True)
    parser.add_argument("--fa2-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--cli",
        type=Path,
        default=Path(__file__).resolve().parents[1] / "Release" / "MapGeneratorCli.exe",
    )
    args = parser.parse_args()
    if args.output.resolve() in {path.resolve() for path in (args.map, args.reference, args.state)}:
        parser.error("the rendered output needs its own path")

    subprocess.run(
        [
            str(args.cli.resolve()),
            "--render-map", str(args.map.resolve()),
            "--render-png", str(args.output.resolve()),
            "--render-state", str(args.state.resolve()),
            "--game-root", str(args.game_root.resolve()),
            "--fa2-root", str(args.fa2_root.resolve()),
            "--render-lighting", "normal",
        ],
        check=True,
    )
    with Image.open(args.reference) as baseline, Image.open(args.output) as output:
        result = {"reference_size": baseline.size, "output_size": output.size}
        if baseline.size != output.size:
            print(json.dumps(result))
            return 1
        diff = ImageChops.difference(baseline.convert("RGB"), output.convert("RGB"))
        unequal = ImageChops.lighter(ImageChops.lighter(diff.getchannel(0), diff.getchannel(1)), diff.getchannel(2))
        result["different_pixels"] = baseline.width * baseline.height - unequal.histogram()[0]
        result["bounds"] = unequal.getbbox()
        print(json.dumps(result))
        return int(result["different_pixels"] != 0)


if __name__ == "__main__":
    raise SystemExit(main())
