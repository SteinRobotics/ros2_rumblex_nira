#!/usr/bin/env python3

# Allow direct execution as well as package imports.
if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_nira import EXPORT_DIR

from build123d import Compound, Pos, Rot, export_step, export_stl, RevoluteJoint, RigidJoint


from utils.colors import COLOR_DARK_GRAY
import common.servo_feetech_hls3950m as servo_feetech_hls3950m
import common.bracket_inclined as bracket_inclined
from utils.ocp_utils import show

from common import bracket_bottom


def build_assembly(side: str) -> Compound:
    if side not in ("left", "right"):
        raise ValueError(f"Unknown leg side {side!r}")
    servo = servo_feetech_hls3950m.build_model()
    servo.color = COLOR_DARK_GRAY

    bracket_bottom_placed = bracket_bottom.build_bracket()
    servo.joints["mount_bottom"].connect_to(bracket_bottom_placed.joints["servo_mount"])
    bracket_bottom_placed.color = COLOR_DARK_GRAY

    inclined_bracket = bracket_inclined.build_bracket()
    inclined_bracket.color = COLOR_DARK_GRAY
    bracket_bottom_placed.joints["plate_mount"].connect_to(
        inclined_bracket.joints["plate_mount"])
    # Keep the knee slope identical on both sides. Turn the left motor and
    # its bottom bracket together, but turn only the inclined bracket on the right.
    pivot_y = (servo_feetech_hls3950m.HORN_MID_Y if side == "left"
               else bracket_bottom_placed.joints["plate_mount"].location.position.Y)
    pivot = Pos(Y=pivot_y)
    turn = pivot * Rot(Z=180) * pivot.inverse()
    if side == "left":
        servo = turn * servo
        bracket_bottom_placed = turn * bracket_bottom_placed
    inclined_placed = turn * inclined_bracket

    femur = Compound(children=[servo, bracket_bottom_placed, inclined_placed])
    RevoluteJoint("femur_to_coxa_revolute", femur, axis=servo_feetech_hls3950m.HORN_AXIS)
    RigidJoint("femur_to_tibia_fixed", femur, inclined_placed.joints["fixed"].location)
    return femur


def main() -> None:
    for side in ("left", "right"):
        assembly = build_assembly(side)
        name = f"assembly_femur_{side}"
        for fmt, export in (("step", export_step), ("stl", export_stl)):
            directory = EXPORT_DIR / fmt
            directory.mkdir(parents=True, exist_ok=True)
            export(assembly, str(directory / f"{name}.{fmt}"))
        show(assembly, name=name, clear=True)


if __name__ == "__main__":
    main()
