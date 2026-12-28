"""Feetech sheet-metal brackets in the HLS3950M servo frame (mm)."""

from math import sqrt

from build123d import (
    BuildLine, BuildPart, BuildSketch, CenterArc, Circle, Line, Locations,
    Mode, Plane, Polygon, Pos, RigidJoint, extrude, fillet, make_face,
)

from common import servo_feetech_hls3950m as servo

SHEET = 1.5
INSIDE_RADIUS = 0.75
OUTSIDE_RADIUS = INSIDE_RADIUS + SHEET
FRONT = servo.FRONT_Y
REAR = servo.REAR_Y
MID_Y = servo.BODY_Y / 2
PITCH_RADIUS = 7.0


def diagonal_holes():
    """M3 clearance centres relative to the plate centre."""
    d = PITCH_RADIUS / sqrt(2)
    return ((-d, d), (-d, -d), (d, -d), (d, d))


def plate_holes(mode=Mode.SUBTRACT):
    """Draw the nine-hole kit pattern in the active plate sketch."""
    Circle(4.5, mode=mode)
    d = PITCH_RADIUS
    with Locations((d, 0), (-d, 0), (0, d), (0, -d)):
        Circle(1.1, mode=mode)
    with Locations(*diagonal_holes()):
        Circle(1.6, mode=mode)


def bent_plate(width):
    """Outer face at Z=0, with both quarter bends ending at the flange tangencies."""
    a = FRONT + INSIDE_RADIUS
    b = REAR - INSIDE_RADIUS
    r = OUTSIDE_RADIUS
    with BuildPart() as plate:
        with BuildSketch(Plane.YZ):
            with BuildLine():
                CenterArc((a, r), r, 180, 90)
                Line((a, 0), (b, 0))
                CenterArc((b, r), r, -90, 90)
                Line((REAR + SHEET, r), (REAR, r))
                CenterArc((b, r), INSIDE_RADIUS, 0, -90)
                Line((b, SHEET), (a, SHEET))
                CenterArc((a, r), INSIDE_RADIUS, -90, -90)
                Line((FRONT, r), (FRONT - SHEET, r))
            make_face()
        extrude(amount=width / 2, both=True)
        with BuildSketch(Plane.XY):
            with Locations((0, MID_Y)):
                plate_holes(mode=Mode.ADD)
        extrude(amount=SHEET, mode=Mode.SUBTRACT)
    return plate.part


def flange(outline, rounded, holes, radius):
    """Flange at the front datum with selected 1 mm corner rounds. Keep the bend seam straight."""
    with BuildPart() as flange:
        with BuildSketch(Plane.XZ.offset(-FRONT)) as sketch:
            Polygon(*outline, align=None)
            fillet([v for v in sketch.vertices() if (v.X, v.Y) in rounded], radius=1)
            with Locations(*holes):
                Circle(radius, mode=Mode.SUBTRACT)
        extrude(amount=SHEET)
    return flange.part


def assemble(plate, front, rear, mount, center):
    part = plate + front + Pos(0, REAR - FRONT + SHEET, 0) * rear
    RigidJoint("servo_mount", part, mount.location)
    RigidJoint("plate_mount", part, Plane(origin=center, x_dir=(0, 1, 0), z_dir=(0, 0, 1)).location)
    return part
