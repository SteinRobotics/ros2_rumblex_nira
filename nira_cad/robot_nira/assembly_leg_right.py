#!/usr/bin/env python3
"""Nira right legs on the lower half of the torso drawing."""

if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from build123d import Compound

from robot_nira import assembly_femur, assembly_tibia, leg_common

MOUNTS = {
    "right_front": "right_down",
    "right_mid": "center_down",
    "right_back": "left_down",
}


def attach_leg(servo, *, coxa_angle=0.0, femur_angle=0.0, tibia_angle=-180.0) -> Compound:
    return leg_common.connect_leg(
        servo, assembly_femur.build_assembly("right"), assembly_tibia.build_assembly("right"),
        coxa_angle, femur_angle, tibia_angle,
    )


def build_assembly() -> Compound:
    servo = leg_common.middle_servo(MOUNTS["right_mid"])
    return Compound(children=[servo, attach_leg(servo)])


if __name__ == "__main__":
    leg_common.export_leg(build_assembly(), "assembly_leg_right")
