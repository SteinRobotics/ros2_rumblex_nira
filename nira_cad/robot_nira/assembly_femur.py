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

# Turn the femur over about its length, keeping both horns seated in the coxa.
FEMUR_ROLL = 180.0  # degrees about local Z

def build_assembly() -> Compound:
    servo = servo_feetech_hls3950m.build_model()
    servo.color = COLOR_DARK_GRAY

    bracket_bottom_placed = bracket_bottom.build_bracket()
    servo.joints["mount_bottom"].connect_to(bracket_bottom_placed.joints["servo_mount"])
    bracket_bottom_placed.color = COLOR_DARK_GRAY

    inclined_bracket = bracket_inclined.build_bracket()
    inclined_bracket.color = COLOR_DARK_GRAY
    bracket_bottom_placed.joints["plate_mount"].connect_to(
        inclined_bracket.joints["plate_mount"])
    inclined_placed = inclined_bracket

    horn_mid_y = servo_feetech_hls3950m.HORN_MID_Y
    roll = Pos(0, horn_mid_y, 0) * Rot(0, 0, FEMUR_ROLL) * Pos(0, -horn_mid_y, 0)
    servo = roll * servo
    bracket_bottom_placed = roll * bracket_bottom_placed
    inclined_placed = roll * inclined_placed

    femur = Compound(children=[servo, bracket_bottom_placed, inclined_placed])
    # The rear horn now occupies the original front mating face. Keep the
    # incoming interface fixed; the tibia interface follows the rolled bracket.
    RevoluteJoint("femur_to_coxa_revolute", femur, axis=servo_feetech_hls3950m.HORN_AXIS)
    RigidJoint("femur_to_tibia_fixed", femur, inclined_placed.joints["fixed"].location)
    return femur


def main() -> None:
    assembly = build_assembly()
    EXPORT_DIR.mkdir(parents=True, exist_ok=True)
    (EXPORT_DIR / "stl").mkdir(parents=True, exist_ok=True)
    (EXPORT_DIR / "step").mkdir(parents=True, exist_ok=True)
    export_step(assembly, str(EXPORT_DIR / "step/assembly_femur.step"))
    export_stl(assembly, str(EXPORT_DIR / "stl/assembly_femur.stl"))

    show(assembly, name="assembly_femur", clear=True)


if __name__ == "__main__":
    main()
