"""Feetech bottom bracket in the HLS3950M servo frame (mm)."""

if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from functools import lru_cache

from build123d import Pos, Rot

from common import _bracket_feetech as sheet
from common import servo_feetech_hls3950m as servo

PLATE_WIDTH = 25.0
BOTTOM_Z = -5.65


def _flange(lower_z):
    top = lower_z + 3.25
    half = PLATE_WIDTH / 2
    right = [
        (half, BOTTOM_Z + sheet.OUTSIDE_RADIUS), (half, top), (7, top),
        (7, 1.05), (3.25, 1.05), (3.25, -1.45),
    ]
    outline = right + [(-x, z) for x, z in reversed(right)]
    holes = [(x, lower_z) for x in (-servo.HOLE_X, servo.HOLE_X)]
    rounded = [(x, z) for x, z in outline if z == top or (abs(x) == 3.25 and z == 1.05)]
    return sheet.flange(outline, rounded, holes, servo.M2_R)


@lru_cache(maxsize=1)
def _template():
    center = (0, sheet.MID_Y, BOTTOM_Z)
    plate = Pos(Z=BOTTOM_Z) * sheet.bent_plate(PLATE_WIDTH)
    front = _flange(servo.FRONT_HOLE_Z_LOW)
    rear = _flange(servo.HOLE_Z_LOW)
    mount = servo.MOUNT_FRAMES["mount_bottom"]
    return sheet.assemble(plate, front, rear, mount, center)


def build_bracket():
    return _template().moved(Rot())


if __name__ == "__main__":
    from common.export_utils import export_common_part

    export_common_part(build_bracket(), "bracket_bottom")
