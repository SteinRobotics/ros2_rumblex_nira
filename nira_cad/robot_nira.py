#!/usr/bin/env python3
"""Export Nira assemblies and copy their STL files to the description meshes."""

from pathlib import Path
from shutil import copy2

from robot_nira import EXPORT_DIR, assembly_complete, assembly_coxa, assembly_femur, assembly_tibia
from robot_nira import assembly_head, assembly_torso_with_servos


def main() -> None:
    for assembly in (
        assembly_complete, assembly_coxa, assembly_femur, assembly_tibia, assembly_head, assembly_torso_with_servos
    ):
        assembly.main()

    mesh_dir = Path(__file__).resolve().parent.parent / "nira_description" / "meshes" / "nira"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    # Only publish the current assemblies, even if older local exports exist.
    for part in (
        "complete", "coxa", "head", "torso_servo",
        "femur_left", "femur_right", "tibia_left", "tibia_right",
    ):
        name = f"assembly_{part}.stl"
        copy2(EXPORT_DIR / "stl" / name, mesh_dir / name)


if __name__ == "__main__":
    main()
