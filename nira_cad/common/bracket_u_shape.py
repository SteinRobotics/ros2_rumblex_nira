"""Feetech U-bracket in the coxa assembly (mm).

Each ear uses three of the four HLS3950M horn threads. The bridge has
its own mounting pattern for the inclined bracket.
"""

# Allow direct execution as well as package imports.
if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from build123d import (
    BuildLine, BuildPart, BuildSketch, Circle, Line, Location, Locations,
    Mode, Part, Plane, Rectangle, RigidJoint, ThreePointArc,
    extrude, insert, make_face,
)

from common import _bracket_feetech as sheet
from common.servo_feetech_hls3950m import HORN_BOLT_RADIUS
from common.export_utils import export_common_part
from utils.ocp_utils import show

# Retain the fitted coxa datums. Profile dimensions are estimates from
# the HLS3950M A/0 kit photograph (page 8), scaled to the horn pitch.
PLATE_W = 41.0
PLATE_D = 20.0
PLATE_T = 2.0
LEG_T = 2.0
AXIS_DEPTH = 29.5  # inner bridge face to horn axis
TIP_EXTENSION = 5.0
SLOT_RADIUS = 4.0
HORN_CLEARANCE_D = 3.2


def leg_solid() -> Part:
    """Ear in the YZ plane, with an open slot between two rounded tabs."""
    half = PLATE_D / 2
    slot = SLOT_RADIUS
    tab_radius = (half - slot) / 2
    tab_center = half - tab_radius
    axis = -AXIS_DEPTH
    tip = axis - TIP_EXTENSION
    shoulder = tip + tab_radius
    pitch = HORN_BOLT_RADIUS
    with BuildPart() as leg:
        with BuildSketch(Plane.YZ):
            with BuildLine():
                Line((-half, 0), (half, 0))
                Line((half, 0), (half, shoulder))
                ThreePointArc((half, shoulder), (tab_center, tip), (slot, shoulder))
                Line((slot, shoulder), (slot, axis))
                ThreePointArc((slot, axis), (0, axis + slot), (-slot, axis))
                Line((-slot, axis), (-slot, shoulder))
                ThreePointArc((-slot, shoulder), (-tab_center, tip), (-half, shoulder))
                Line((-half, shoulder), (-half, 0))
            make_face()
            with Locations((-pitch, axis), (pitch, axis), (0, axis + pitch)):
                Circle(HORN_CLEARANCE_D / 2, mode=Mode.SUBTRACT)
        extrude(amount=LEG_T)
    return leg.part


def top_plate_solid() -> Part:
    """Bridge with the central mounting pattern shared by the kit brackets."""
    with BuildPart() as plate:
        with BuildSketch(Plane.XY):
            Rectangle(PLATE_W, PLATE_D)
            sheet.plate_holes()
        extrude(amount=PLATE_T)
    return plate.part


def build_bracket() -> Part:
    leg = leg_solid()
    plate = top_plate_solid()

    with BuildPart() as bracket:
        insert(plate)
        insert(leg.locate(Location((-PLATE_W / 2, 0, 0))))
        insert(leg.locate(Location((PLATE_W / 2 - LEG_T, 0, 0))))

        # Inner mating face on the left leg, at the horn axis.
        RigidJoint(
            label="fixed",
            joint_location=Location(
                Plane(
                    origin=(-PLATE_W / 2 + LEG_T, 0, -AXIS_DEPTH),
                    x_dir=(0, 0, 1),
                    z_dir=(1, 0, 0),
                )
            ),
        )

    return bracket.part


def main() -> None:
    bracket = build_bracket()
    export_common_part(bracket, "bracket_u_shape")
    show(bracket, name="bracket_u_shape", clear=True)


if __name__ == "__main__":
    main()
