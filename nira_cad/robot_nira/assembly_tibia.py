#!/usr/bin/env python3

# Allow direct execution as well as package imports.
if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_nira import EXPORT_DIR

from build123d import Compound, Pos, Rot, export_step, export_stl, RevoluteJoint

from utils.colors import COLOR_DARK_GRAY

import robot_nira.assembly_foot as assembly_foot
import robot_nira.foot_common as foot_common
import common.servo_feetech_hls3950m as servo_feetech_hls3950m

from utils.ocp_utils import show


def build_assembly(side: str) -> Compound:
    if side not in ("left", "right"):
        raise ValueError(f"Unknown leg side {side!r}")
    servo = servo_feetech_hls3950m.build_model()
    servo.color = COLOR_DARK_GRAY
    # Swap the cheeks with the servo so each asymmetric hole pattern
    # stays on its matching face. The toe still extends along local +X.
    left = side == "left"
    foot_assembly = assembly_foot.build_assembly(front_at_base=left)
    if left:
        pivot = Pos(Y=servo_feetech_hls3950m.HORN_MID_Y)
        servo = pivot * Rot(Z=180) * pivot.inverse() * servo
    mount = servo.joints["mount_front" if left else "mount_rear"].location.position
    foot_placed = Pos(mount.X, mount.Y + foot_common.THICKNESS, mount.Z) * Rot(X=90) * foot_assembly

    # Roll around the midpoint between the horn faces at shaft height.
    # This swaps front and rear horns while keeping them seated in the bracket.
    horn_mid_y = servo_feetech_hls3950m.HORN_MID_Y
    roll_center = Pos(0, horn_mid_y, servo_feetech_hls3950m.HORN_Z_CTR)
    roll = roll_center * Rot(X=180) * roll_center.inverse()
    servo = roll * servo
    foot_placed = roll * foot_placed

    foot_servo = Compound(children=[servo, foot_placed])
    RevoluteJoint("tibia_to_femur_revolute", foot_servo, axis=servo_feetech_hls3950m.HORN_AXIS)
    return foot_servo


def main() -> None:
    for side in ("left", "right"):
        assembly = build_assembly(side)
        name = f"assembly_tibia_{side}"
        for fmt, export in (("step", export_step), ("stl", export_stl)):
            directory = EXPORT_DIR / fmt
            directory.mkdir(parents=True, exist_ok=True)
            export(assembly, str(directory / f"{name}.{fmt}"))
        show(assembly, name=name, clear=True)


if __name__ == "__main__":
    main()
