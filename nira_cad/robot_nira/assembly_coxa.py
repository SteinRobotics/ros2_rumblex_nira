#!/usr/bin/env python3

# Allow direct execution as well as package imports.
if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from build123d import Compound, Pos, RigidJoint, Rot

from common import bracket_inclined, bracket_u_shape, servo_feetech_hls3950m as servo
from common.export_utils import export_sides
from utils.colors import COLOR_DARK_GRAY


def _center_xy_below(part, reference_bb):
    """Centre the bracket's top mounting face under the reference plate."""
    mount = part.joints["plate_mount"].location.position
    return Pos(
        reference_bb.center().X - mount.X,
        reference_bb.center().Y - mount.Y,
        reference_bb.min.Z - mount.Z,
    ) * part


def build_assembly(side: str) -> Compound:
    if side not in ("left", "right"):
        raise ValueError(f"Unknown leg side {side!r}")
    bracket_inclined_part = bracket_inclined.build_bracket()
    bracket_inclined_part.color = COLOR_DARK_GRAY

    bracket_straight = bracket_u_shape.build_bracket()
    bracket_straight.color = COLOR_DARK_GRAY

    bracket_straight_placed = Rot(180, 0, 90) * bracket_straight

    bracket_inclined_placed = _center_xy_below(
        Rot(bracket_inclined.THETA_DEG, 0, 0) * bracket_inclined_part,
        bracket_straight_placed.bounding_box(),
    )

    # The left femur's rear face occupies the near end of the inclined bracket.
    coxa = Compound(children=[
        bracket_straight_placed, bracket_inclined_placed,
        *servo.bracket_horns(bracket_straight_placed, front_at_mount=True),
        *servo.bracket_horns(bracket_inclined_placed, front_at_mount=side == "right"),
    ])
    RigidJoint("body_to_coxa_fixed", coxa, bracket_straight_placed.joints["fixed"].location)
    RigidJoint("coxa_to_femur_fixed", coxa, bracket_inclined_placed.joints["fixed"].location)
    return coxa


if __name__ == "__main__":
    export_sides("assembly_coxa", build_assembly)
