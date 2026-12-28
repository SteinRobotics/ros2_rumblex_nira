"""Assembly and export helpers for both Nira leg orientations."""

from build123d import Compound, Pos, export_step

from common import servo_feetech_hls3950m
from robot_nira import (
    EXPORT_DIR, assembly_coxa, assembly_femur, assembly_tibia, assembly_torso_with_servos, torso_common,
)
from utils.ocp_utils import show


def connect_leg(servo, side, coxa_angle, femur_angle, tibia_angle) -> Compound:
    """Connect the three horn interfaces with angles in CAD degrees."""
    coxa = assembly_coxa.build_assembly(side)
    femur = assembly_femur.build_assembly(side)
    tibia = assembly_tibia.build_assembly(side)
    servo.joints["rotation"].connect_to(
        coxa.joints["body_to_coxa_fixed"], angle=coxa_angle % 360
    )
    coxa.joints["coxa_to_femur_fixed"].connect_to(
        femur.joints["femur_to_coxa_revolute"], angle=femur_angle % 360
    )
    femur.joints["femur_to_tibia_fixed"].connect_to(
        tibia.joints["tibia_to_femur_revolute"], angle=tibia_angle % 360
    )
    return Compound(children=[coxa, femur, tibia])


def middle_servo(mount):
    """Orient the standalone leg as mounted, with its torso pivot at the origin."""
    pose = assembly_torso_with_servos.servo_location(torso_common.SERVO_CUTOUT_CONFIGS[mount])
    servo = pose * servo_feetech_hls3950m.build_model(include_horns=False)
    return Pos(-servo.joints["rotation"].location.position) * servo


def export_leg(assembly, name):
    directory = EXPORT_DIR / "step"
    directory.mkdir(parents=True, exist_ok=True)
    export_step(assembly, str(directory / f"{name}.step"))
    show(assembly, name=name, clear=True)
