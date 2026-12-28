#!/usr/bin/env python3

# Allow direct execution as well as package imports.
if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_nira import EXPORT_DIR

from build123d import Compound, Pos, Rot, export_stl, RigidJoint

from common import servo_feetech_hls3950m as servo
from utils.colors import COLOR_DARK_GRAY
import common.bracket_inclined as bracket_inclined
import common.bracket_u_shape as bracket_u_shape
from utils.ocp_utils import show


def _center_xy_below(part, reference_bb):
    """Centre the bracket's top mounting face under the reference plate."""
    mount = part.joints["plate_mount"].location.position
    return Pos(
        reference_bb.center().X - mount.X,
        reference_bb.center().Y - mount.Y,
        reference_bb.min.Z - mount.Z,
    ) * part


def build_assembly() -> Compound:
    bracket_inclined_part = bracket_inclined.build_bracket()
    bracket_inclined_part.color = COLOR_DARK_GRAY

    bracket_straight = bracket_u_shape.build_bracket()
    bracket_straight.color = COLOR_DARK_GRAY

    bracket_straight_placed = Rot(180, 0, 90) * bracket_straight

    bracket_inclined_placed = _center_xy_below(
        Rot(bracket_inclined.THETA_DEG, 0, 0) * bracket_inclined_part,
        bracket_straight_placed.bounding_box(),
    )

    # Both disks are bolted to the moving U-bracket. Its fixed frame points
    # from the drive face toward the rear face along the servo's local +Y.
    mount = bracket_straight_placed.joints["fixed"].location
    to_bracket = mount * Rot(X=90) * Pos(0, -servo.HORN_FRONT_FACE_Y, -servo.HORN_Z_CTR)
    front = to_bracket * servo.build_front_horn()
    rear = to_bracket * servo.build_rear_horn()
    front.label, rear.label = "horn_front", "horn_rear"
    front.color = rear.color = COLOR_DARK_GRAY

    coxa = Compound(children=[bracket_straight_placed, bracket_inclined_placed, front, rear])
    RigidJoint("body_to_coxa_fixed", coxa, mount)
    RigidJoint("coxa_to_femur_fixed", coxa, bracket_inclined_placed.joints["fixed"].location)
    return coxa


def main() -> None:
    assembly = build_assembly()
    EXPORT_DIR.mkdir(parents=True, exist_ok=True)
    (EXPORT_DIR / "stl").mkdir(parents=True, exist_ok=True)
    export_stl(assembly, str(EXPORT_DIR / "stl/assembly_coxa.stl"))
    show(assembly, name="assembly_coxa", clear=True)


if __name__ == "__main__":
    main()
