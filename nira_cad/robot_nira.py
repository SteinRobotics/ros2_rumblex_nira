#!/usr/bin/env python3
"""Build and validate the Nira ROS meshes without starting a CAD viewer."""

import argparse
import os
from pathlib import Path
from shutil import copy2
import subprocess
import sys
from tempfile import TemporaryDirectory

from build123d import Compound, Location, export_stl

from robot_nira import EXPORT_DIR, assembly_complete

CAD = Path(__file__).resolve().parent
MESH_DIR = CAD.parent / "nira_description/meshes/nira"


def export_meshes(directory):
    """Export the same solids as the standing assembly in their local link frames."""
    robot = assembly_complete.build_assembly()
    torso, _, head, *legs = robot.children
    parts = {"complete": robot, "torso_servo": torso, "head": head}
    by_name = {leg.label: leg for leg in legs}
    for side in ("left", "right"):
        leg = by_name[f"leg_{side}_mid"]
        for segment, part in zip(("coxa", "femur", "tibia"), leg.children, strict=True):
            parts[f"{segment}_{side}"] = part
    for name, part in parts.items():
        path = directory / f"assembly_{name}.stl"
        # Strip only the outer placement. Deep-copying a link also copies its parent robot.
        local = Compound(part.wrapped.Located(Location().wrapped))
        if not export_stl(local, path):
            raise RuntimeError(f"STL export failed for {path.name}")
        print(f"Exported {path.name}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--local-only", action="store_true", help="Leave nira_description untouched")
    args = parser.parse_args()
    output = EXPORT_DIR / "stl"
    output.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output) as temp:
        staging = Path(temp)
        export_meshes(staging)
        # Run the same CAD/URDF comparisons as the test suite before replacing any working meshes.
        subprocess.run(
            [sys.executable, "-m", "unittest", "discover", "-s", "tests", "-p", "test_nira_urdf.py", "-v"],
            cwd=CAD, env=dict(os.environ, NIRA_MESH_DIR=str(staging)), check=True,
        )
        for path in staging.glob("*.stl"):
            path.replace(output / path.name)
            if not args.local_only:
                copy2(output / path.name, MESH_DIR / path.name)


if __name__ == "__main__":
    main()
