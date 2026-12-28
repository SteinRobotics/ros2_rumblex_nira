"""Feetech side bracket in the HLS3950M servo frame (mm)."""

if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from functools import lru_cache

from build123d import Pos, Rot

from common import _bracket_feetech as sheet
from common import servo_feetech_hls3950m as servo

SIDE_X = 18.6364
SIDE_Z = 14.8
SIDE_HEIGHT = 29.5


def side_plate_holes():
    """M3 clearance centres in the camera adapter's XZ drawing."""
    return sheet.diagonal_holes()


def _flange(lower_z):
    shoulder = lower_z + 3.0
    seam = SIDE_X - sheet.OUTSIDE_RADIUS
    low, high = SIDE_Z - SIDE_HEIGHT / 2, SIDE_Z + SIDE_HEIGHT / 2
    # The upper ear is clipped to clear the horn. The waist clears the case.
    outline = [
        (seam, low), (7.05, low), (7.05, shoulder), (14.06, shoulder),
        (14.06, 24.475), (7.05, 24.475), (7.05, 26.9), (9.5, high), (seam, high),
    ]
    holes = [(servo.HOLE_X, z) for z in (lower_z, servo.HOLE_Z_HIGH)]
    return sheet.flange(outline, outline[1:-1], holes, 1.15)


@lru_cache(maxsize=1)
def _template():
    center = (SIDE_X, sheet.MID_Y, SIDE_Z)
    plate = Pos(SIDE_X, 0, SIDE_Z) * Rot(Y=-90) * sheet.bent_plate(SIDE_HEIGHT)
    front = _flange(servo.FRONT_HOLE_Z_LOW)
    rear = _flange(servo.HOLE_Z_LOW)
    mount = servo.MOUNT_FRAMES["mount_side"]
    return sheet.assemble(plate, front, rear, mount, center)


def build_bracket():
    return _template().moved(Rot())


if __name__ == "__main__":
    from common.export_utils import export_common_part

    export_common_part(build_bracket(), "bracket_side")
