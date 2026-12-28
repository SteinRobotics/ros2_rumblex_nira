#!/usr/bin/env python3
"""Nira left legs on the upper half of the torso drawing."""

if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from build123d import Compound

from robot_nira import assembly_femur, assembly_tibia, leg_common

MOUNTS = {
    "left_front": "right_up",
    "left_mid": "center_up",
    "left_back": "left_up",
}


def attach_leg(servo, *, coxa_angle=0.0, femur_angle=0.0, tibia_angle=-180.0) -> Compound:
    return leg_common.connect_leg(
        servo, assembly_femur.build_assembly("left"), assembly_tibia.build_assembly("left"),
        coxa_angle, femur_angle, tibia_angle,
    )


def build_assembly() -> Compound:
    servo = leg_common.middle_servo(MOUNTS["left_mid"])
    return Compound(children=[servo, attach_leg(servo)])


if __name__ == "__main__":
    leg_common.export_leg(build_assembly(), "assembly_leg_left")
