import argparse
import math
from pathlib import Path
import shutil
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(
        description="Convert Blender maps into RMF building maps"
    )

    parser.add_argument("blend_file", type=Path)
    parser.add_argument("output_dir", type=Path)
    parser.add_argument("--scale", type=float, required=True)
    parser.add_argument("--blender", default="blender")

    args = parser.parse_args()

    blend_file = args.blend_file.resolve()
    output_dir = args.output_dir.resolve()

    exporter = Path(__file__).resolve().with_name(
        "export_assets.py"
    )

    blender = shutil.which(args.blender)

    if not blend_file.is_file():
        parser.error(f"Blender file not found: {blend_file}")

    if not math.isfinite(args.scale) or args.scale <= 0:
        parser.error("Scale must be finite and positive")

    if blender is None:
        parser.error("Blender executable not found")

    if not exporter.is_file():
        parser.error(f"Exporter not found: {exporter}")

    command = [
        blender,
        "--background",
        "--disable-autoexec",
        str(blend_file),
        "--python-exit-code", "1",
        "--python", str(exporter),
        "--",
        str(output_dir),
        str(args.scale)
    ]

    try:
        return subprocess.run(command, check=False).returncode
    except OSError as exc:
        print(f"Could not launch Blender: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())