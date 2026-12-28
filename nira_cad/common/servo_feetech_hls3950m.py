#!/usr/bin/env python3
"""Feetech HLS3950M servo and shared mounting cutouts."""

# Allow direct execution as well as package imports.
if __package__ in (None, ""):
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from functools import lru_cache
from math import cos, pi, sin
from pathlib import Path

from build123d import (
    Axis, Box, BuildPart, BuildSketch, Circle, Cylinder, ExportDXF, GeomType,
    Location, Locations, Mode, Part, Plane, PolarLocations, Polygon, Pos, Rectangle,
    RectangleRounded, RevoluteJoint, RigidJoint, Rot, Sketch, chamfer, extrude, insert,
)

from common.export_utils import GENERATED_DIR, export_common_part

from utils.colors import COLOR_DARK_GRAY
from utils.geometry_utils import mirror_points_vertical_axis as mirror_y
from utils.ocp_utils import show

# Feetech HLS3950M-C001 A/0 (2024-04-25), pp. 6–7. All lengths in mm.
# https://www.feetech.cn/Data/feetechrc/upload/file/20240823/6386000661843288188921562.pdf
BODY_W, BODY_Y, BODY_H = 24.72, 29.0, 45.22
CASE_FLANGE_THICKNESS = 1.5
CASE_FLANGE_HEIGHT = 29.6  # estimated rail height above the upper M2 row
FRONT_Y = -CASE_FLANGE_THICKNESS
REAR_Y = BODY_Y + CASE_FLANGE_THICKNESS

# Keep Nira's fitted seating planes and shaft axis. Horn lengths include hubs.
HORN_Z_CTR = 35.0
HORN_FRONT_FACE_Y = -4.25
HORN_BACK_FACE_Y = BODY_Y + 3.75
HORN_MID_Y = (HORN_FRONT_FACE_Y + HORN_BACK_FACE_Y) / 2
HORN_R = 19.95 / 2
HORN_BOLT_RADIUS = 7.0
HORN_CLEARANCE_D = 3.2  # Assumed M3 clearance in mating brackets
HORN_FRONT_Y, HORN_BACK_Y = 4.5, 3.1
FRONT_HUB_END = HORN_FRONT_FACE_Y + HORN_FRONT_Y
REAR_HUB_END = HORN_BACK_FACE_Y - HORN_BACK_Y
HORN_AXIS = Axis((0, HORN_FRONT_FACE_Y, HORN_Z_CTR), (0, 1, 0))

# The fitted laser-cut plates establish the undimensioned lower row offset.
M2_R = 1.0
HOLE_X = 20.5 / 2
HOLE_COLUMNS = (-HOLE_X, HOLE_X)
HOLE_Z_LOW, HOLE_Z_HIGH = 2.60, 27.05
FRONT_LOWER_HOLE_OFFSET = 4.0
FRONT_HOLE_Z_LOW = HOLE_Z_LOW + FRONT_LOWER_HOLE_OFFSET
FRONT_ROWS = (FRONT_HOLE_Z_LOW, HOLE_Z_HIGH)
REAR_ROWS = (HOLE_Z_LOW, HOLE_Z_HIGH)
DRAWING_Z = sum(REAR_ROWS) / 2
BORE_DEPTH = 4.0  # illustrative blind depth, not a thread engagement specification

# Estimated socket envelopes and locations from the rear view.
CONNECTOR_X = (-4.65, 4.65)
CONNECTOR_Z = 21.4
SOCKET_W, SOCKET_H = 8.9, 4.8
PIN_PITCH = 2.54


def _face(x, y, z, direction):
    return Plane(origin=(x, y, z), x_dir=(1, 0, 0), z_dir=(0, direction, 0))


MOUNT_FRAMES = {
    "horn_front": _face(0, HORN_FRONT_FACE_Y, HORN_Z_CTR, -1),
    "horn_rear": _face(0, HORN_BACK_FACE_Y, HORN_Z_CTR, 1),
    "mount_front": _face(0, FRONT_Y, DRAWING_Z, -1),
    "mount_rear": _face(0, REAR_Y, DRAWING_Z, 1),
    # These two frames follow the matching bracket's servo_mount convention.
    "mount_side": Plane(origin=(HOLE_X, REAR_Y, DRAWING_Z), x_dir=(0, 0, 1), z_dir=(0, -1, 0)),
    "mount_bottom": _face(0, FRONT_Y, FRONT_HOLE_Z_LOW, 1),
    "connector_1": _face(CONNECTOR_X[0], REAR_Y, CONNECTOR_Z, 1),
    "connector_2": _face(CONNECTOR_X[1], REAR_Y, CONNECTOR_Z, 1),
}


# Shared foot/body cutout profiles in drawing coordinates (mm).
CUTOUT_PREVIEW_THICKNESS = 1.5
SERVO_CUTOUT_HEIGHT = 15.0


SERVO_BACK_CUTOUT_RIGHT = [
    (  9.75,  -9.75),
    (  9.75,   2.25),
    ( 10.75,   2.25),
    ( 10.75,   9.25),
    (  6.75,   9.25),
    (  6.75,  11.5),
    (  10.0,  SERVO_CUTOUT_HEIGHT),
    (  15.0,  SERVO_CUTOUT_HEIGHT),
    (  15.0,  18.0),
]

SERVO_BACK_CUTOUT = (
    SERVO_BACK_CUTOUT_RIGHT
    + mirror_y(list(reversed(SERVO_BACK_CUTOUT_RIGHT)))
)

SERVO_FRONT_CUTOUT_RIGHT = [
    ( 7.25, -14.5),
    (  7.25,  11.5),
    (  10.0,  SERVO_CUTOUT_HEIGHT),
    (  15.0,  SERVO_CUTOUT_HEIGHT),
    (  15.0,  18.0),
]

SERVO_FRONT_CUTOUT = (
    SERVO_FRONT_CUTOUT_RIGHT
    + mirror_y(list(reversed(SERVO_FRONT_CUTOUT_RIGHT)))
)

OUTLINE_POINTS_FOR_TESTING = [
    (-15,  -20),
    (  15,  -20),
    (  15,   15),
    ( -15,   15),
]

def _drawing_holes(rows):
    return [(x, z - DRAWING_Z, M2_R) for x in HOLE_COLUMNS for z in rows]


SERVO_BRACKET_HOLES = _drawing_holes(REAR_ROWS)
SERVO_FRONT_BRACKET_HOLES = _drawing_holes(FRONT_ROWS)


def build_cutout_surface(*, side: str = "front") -> Sketch:
    """Build a sample plate sketch with the selected cutout and mounting holes."""
    profiles = {"front": SERVO_FRONT_CUTOUT, "back": SERVO_BACK_CUTOUT}
    if side not in profiles:
        raise ValueError("Cutout side must be 'front' or 'back'")
    holes = SERVO_FRONT_BRACKET_HOLES if side == "front" else SERVO_BRACKET_HOLES
    with BuildSketch() as sketch:
        Polygon(*OUTLINE_POINTS_FOR_TESTING)
        Polygon(*profiles[side], align=None, mode=Mode.SUBTRACT)

        for x, y, radius in holes:
            with Locations((x, y)):
                Circle(radius, mode=Mode.SUBTRACT)

    return sketch.sketch


def export_cutout_dxfs(output_dir: Path | None = None) -> tuple[Path, Path]:
    """Export the front and back sample plates as separate millimetre DXFs."""
    if output_dir is None:
        output_dir = GENERATED_DIR / "nira" / "dxf" / "dxf_1p5mm"
    output_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for side in ("front", "back"):
        surface = build_cutout_surface(side=side)
        path = output_dir / f"servo_feetech_hls3950m_cutout_{side}.dxf"
        exporter = ExportDXF()
        exporter.add_shape(surface)
        exporter.write(path)
        paths.append(path)
    return tuple(paths)


def build_cutout_model(surface: Sketch) -> Part:
    """Extrude a cutout preview sketch into a sample plate."""
    with BuildPart() as model:
        insert(surface)
        extrude(amount=CUTOUT_PREVIEW_THICKNESS)

    return model.part


# ── Model ────────────────────────────────────────────────────────────────────

def _case_slab(y, depth, height, radius, detailed):
    """Rounded XZ profile with a small edge break at the cover seam."""
    with BuildPart(mode=Mode.PRIVATE) as slab:
        with BuildSketch(Plane.XZ.offset(-y)):
            with Locations((0, height / 2)):
                RectangleRounded(BODY_W, height, radius)
        extrude(amount=depth / 2, both=True)
        if detailed:
            chamfer(slab.edges().filter_by(Axis.Y, reverse=True), length=0.15)
    return slab.part


def build_housing(*, detailed=False):
    """Main case with bearing seats at the two different hub depths."""
    with BuildPart() as case:
        insert(_case_slab(BODY_Y / 2, BODY_Y, BODY_H, 2.8, detailed))
        # The front boss enters the case. The rear bearing projects beyond it.
        with Locations((0, FRONT_HUB_END / 2, HORN_Z_CTR)):
            Cylinder(4.6, FRONT_HUB_END, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        with Locations((0, (REAR_HUB_END + BODY_Y) / 2, HORN_Z_CTR)):
            Cylinder(5.0, REAR_HUB_END - BODY_Y, rotation=(90, 0, 0))
    return case.part


def _cover(front, detailed):
    face = FRONT_Y if front else REAR_Y
    inward = 1 if front else -1
    mid = face + inward * CASE_FLANGE_THICKNESS / 2
    with BuildPart() as cover:
        insert(_case_slab(mid, CASE_FLANGE_THICKNESS, CASE_FLANGE_HEIGHT, 1.6, detailed))
        with Locations((0, mid, HORN_Z_CTR)):
            Cylinder(HORN_R + 0.3, CASE_FLANGE_THICKNESS, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        # Keep the outer mounting rails at the original 32 mm spacing.
        with BuildSketch(Plane.XZ.offset(-face)):
            with Locations((0, 12.0 if front else 9.5)):
                RectangleRounded(13.6 if front else 17.0, 21 if front else 14, 1.0)
        extrude(amount=-inward * 0.55, mode=Mode.SUBTRACT)
        if not front:
            with Locations(*[(x, mid, CONNECTOR_Z) for x in CONNECTOR_X]):
                Box(SOCKET_W, CASE_FLANGE_THICKNESS, SOCKET_H, mode=Mode.SUBTRACT)
    return cover.part


def build_front_cover(*, detailed=False):
    return _cover(True, detailed)


def build_rear_cover(*, detailed=False):
    return _cover(False, detailed)


def _horn(front, detailed):
    """Build from the bracket seating face towards the case, then orient in Y."""
    thickness = HORN_FRONT_Y if front else HORN_BACK_Y
    disk = 2.5 if front else 2.1
    with BuildPart() as horn:
        with Locations((0, 0, disk / 2)):
            Cylinder(HORN_R, disk)
        if detailed:
            chamfer(horn.edges().filter_by(GeomType.CIRCLE), length=0.18)
        with Locations((0, 0, (disk + thickness) / 2)):
            Cylinder(4.5, thickness - disk)
        with BuildSketch():
            with PolarLocations(HORN_BOLT_RADIUS, 4):
                Circle(1.5)  # nominal M3 thread envelope
            Circle(1.6 if front else 6.05 / 2)
        extrude(amount=thickness, mode=Mode.SUBTRACT)
        if front:
            # A/0 p. 7 gives 25T and the major diameter, not the tooth form.
            with BuildSketch(Plane.XY.offset(thickness)):
                if detailed:
                    profile = []
                    for i in range(50):
                        angle = i * pi / 25
                        radius = 2.95 if i % 2 else 2.65
                        profile.append((radius * cos(angle), radius * sin(angle)))
                    Polygon(*profile, align=None)
                else:
                    Circle(2.95)
            extrude(amount=-3.6, mode=Mode.SUBTRACT)
    y = HORN_FRONT_FACE_Y if front else HORN_BACK_FACE_Y
    return Pos(0, y, HORN_Z_CTR) * Rot(X=-90 if front else 90) * horn.part


def build_front_horn(*, detailed=False):
    return _horn(True, detailed)


def build_rear_horn(*, detailed=False):
    return _horn(False, detailed)


def bracket_horns(bracket, *, front_at_mount: bool):
    """Seat both disks on the bracket. Its fixed frame points into the gap."""
    mount = bracket.joints["fixed"].location
    if not front_at_mount:
        mount = mount * Pos(Z=HORN_BACK_FACE_Y - HORN_FRONT_FACE_Y) * Rot(X=180)
    pose = mount * Rot(X=90) * Pos(0, -HORN_FRONT_FACE_Y, -HORN_Z_CTR)
    front = pose * build_front_horn()
    rear = pose * build_rear_horn()
    front.label, rear.label = "horn_front", "horn_rear"
    front.color = rear.color = COLOR_DARK_GRAY
    return front, rear


def build_connectors(*, detailed=False):
    """Pair of recessed three-pin sockets. The case forms the socket floor."""
    with BuildPart() as sockets:
        for x in CONNECTOR_X:
            with Locations((x, (BODY_Y + REAR_Y) / 2, CONNECTOR_Z)):
                Box(SOCKET_W, CASE_FLANGE_THICKNESS, SOCKET_H)
                Box(SOCKET_W - 1.0, CASE_FLANGE_THICKNESS, SOCKET_H - 1.0, mode=Mode.SUBTRACT)
            if detailed:
                for dx in (-PIN_PITCH, 0, PIN_PITCH):
                    with Locations((x + dx, BODY_Y + 0.55, CONNECTOR_Z)):
                        Box(0.6, 1.1, 0.6)
    return sockets.part


def build_plug(*, cable_clearance=0.0):
    """Optional plug in its mating frame. Positive local Z points away from the socket."""
    if cable_clearance < 0:
        raise ValueError("Cable clearance cannot be negative")
    with BuildPart() as plug:
        with Locations((0, 0, 3)):
            Box(SOCKET_W - 0.2, SOCKET_H - 0.2, 6)
        with Locations((0, 0, -0.65)):
            Box(SOCKET_W - 1.2, SOCKET_H - 1.2, 1.3)
        for x in (-PIN_PITCH, 0, PIN_PITCH):
            with Locations((x, 0, 0)):
                Box(0.9, 0.9, 3, mode=Mode.SUBTRACT)
        if cable_clearance:
            with Locations((0, 0, 6 + cable_clearance / 2)):
                Cylinder(2.0, cable_clearance)
    RigidJoint("socket", plug.part, Location())
    return plug.part


def _screw_recesses():
    """Flush front screw outlines with cross drives, on the two case levels."""
    for face, x, z in ((FRONT_Y, 10.0, 2.5), (0, 9.25, BODY_H - 2.7)):
        with BuildSketch(Plane.XZ.offset(-face)) as heads:
            with Locations((-x, z), (x, z)):
                Circle(1.65)
                Circle(1.45, mode=Mode.SUBTRACT)
                Rectangle(1.95, 0.42)
                Rectangle(0.42, 1.95)
        extrude(heads.sketch, amount=-0.45, mode=Mode.SUBTRACT)


@lru_cache(maxsize=4)
def _template(detail, include_horns):
    if detail not in ("simplified", "detailed"):
        raise ValueError("Detail must be 'simplified' or 'detailed'")
    detailed = detail == "detailed"
    # Construct independently so nested builders do not add intermediate parts.
    components = [builder(detailed=detailed) for builder in (
        build_housing, build_front_cover, build_rear_cover, build_connectors,
    )]
    if include_horns:
        components.extend((build_front_horn(detailed=detailed), build_rear_horn(detailed=detailed)))
    with BuildPart() as model:
        insert(components)
        for y, inward, rows in ((FRONT_Y, 1, FRONT_ROWS), (REAR_Y, -1, REAR_ROWS)):
            for z in rows:
                with Locations(*[(x, y + inward * BORE_DEPTH / 2, z) for x in HOLE_COLUMNS]):
                    Cylinder(M2_R, BORE_DEPTH, rotation=(90, 0, 0), mode=Mode.SUBTRACT)
        if detailed:
            _screw_recesses()
    part = model.part
    part.label = "HLS3950M"
    part.color = COLOR_DARK_GRAY
    RevoluteJoint("rotation", part, axis=HORN_AXIS)
    for name, frame in MOUNT_FRAMES.items():
        RigidJoint(name, part, frame.location)
    return part


def build_model(detail="simplified", *, include_horns=True) -> Part:
    """Omit the horns when the driven link carries them in an articulated assembly."""
    return _template(detail, include_horns).moved(Rot())


def main() -> None:
    export_cutout_dxfs()
    result = build_model("detailed")
    export_common_part(result, "servo_feetech_hls3950m")
    show(result, name="servo_feetech_hls3950m", clear=True)


if __name__ == "__main__":
    main()
