"""Mechanical relationships shared by Nira parts and assemblies."""

import unittest
from math import sqrt
from build123d import Axis, Cylinder, GeomType, Pos, Vector
from common import servo_feetech_hls3950m as servo
from robot_nira import (
    assembly_femur, assembly_leg_left, assembly_leg_right, assembly_torso,
    assembly_torso_with_servos, board_layout, foot_common, foot_connection,
    torso_common, torso_layer_0, torso_layout,
)
from common import bracket_bottom, bracket_side


class NiraMountingFrameTests(unittest.TestCase):

    def assert_bores(self, face, expected):
        wires = face.inner_wires()
        self.assertEqual(len(wires), len(expected))
        for wire in wires:
            edge, = wire.edges()
            self.assertEqual(edge.geom_type, GeomType.CIRCLE)
            point, radius = min(expected, key=lambda pair: (edge.arc_center - pair[0]).length)
            self.assertLess((edge.arc_center - point).length, 1e-6)
            self.assertAlmostEqual(edge.radius, radius)
            expected.remove((point, radius))

    def test_servo_lower_bores_match_fitted_cutouts(self):
        model = servo.build_model()
        self.assertTrue(model.is_valid)
        for y, lower, opposite, pattern in (
            (-servo.CASE_FLANGE_THICKNESS / 2, 6.6, 2.6, servo.SERVO_FRONT_BRACKET_HOLES),
            (servo.BODY_Y + servo.CASE_FLANGE_THICKNESS / 2, 2.6, 6.6, servo.SERVO_BRACKET_HOLES),
        ):
            for x in (-10.25, 10.25):
                rows = sorted(z + 14.825 for px, z, _ in pattern if px == x)
                self.assertEqual(len(rows), 2)
                for actual, expected in zip(rows, (lower, 27.05)):
                    self.assertAlmostEqual(actual, expected)
                    self.assertFalse(model.is_inside((x, y, expected)))
                self.assertTrue(model.is_inside((x, y, opposite)))

    def test_bracket_bores_align_with_both_servo_flanges(self):
        side = bracket_side.build_bracket()
        bottom = bracket_bottom.build_bracket()
        for bracket in (side, bottom):
            self.assertTrue(bracket.is_valid)
            self.assertEqual(len(bracket.solids()), 1)
            faces = [f for f in bracket.faces().filter_by(Axis.Y) if f.inner_wires()]
            self.assertEqual(len(faces), 4)
            for y, lower in ((-servo.CASE_FLANGE_THICKNESS, 6.6),
                             (servo.BODY_Y + servo.CASE_FLANGE_THICKNESS, 2.6)):
                face = min(faces, key=lambda f: abs(f.center().Y - y))
                if bracket is side:
                    holes = [(Vector(servo.HOLE_X, y, z), 1.15) for z in (lower, 27.05)]
                else:
                    holes = [(Vector(x, y, lower), servo.M2_R) for x in (-servo.HOLE_X, servo.HOLE_X)]
                self.assert_bores(face, holes)

    def test_bracket_plate_patterns(self):
        d = 7 / sqrt(2)
        pattern = [(0, 0, 4.5), (7, 0, 1.1), (-7, 0, 1.1), (0, 7, 1.1), (0, -7, 1.1)]
        pattern.extend((x, y, 1.6) for x in (-d, d) for y in (-d, d))
        for bracket, axis, center, across in (
            (bracket_side.build_bracket(), Axis.X, Vector(18.6364, 14.5, 14.8), Vector(0, 0, 1)),
            (bracket_bottom.build_bracket(), Axis.Z, Vector(0, 14.5, -5.65), Vector(1, 0, 0)),
        ):
            mount = bracket.joints["plate_mount"].location
            self.assertLess((mount.position - center).length, 1e-6)
            faces = [f for f in bracket.faces().filter_by(axis) if len(f.inner_wires()) == 9]
            self.assertEqual(len(faces), 2)
            outer = min(faces, key=lambda f: (f.center() - center).length)
            self.assert_bores(outer, [
                (center + across * x + Vector(0, y, 0), radius) for x, y, radius in pattern
            ])

    def test_drive_horns_face_forward_on_all_six_legs(self):
        mounts = set()
        for module in (assembly_leg_left, assembly_leg_right):
            for name, mount in module.MOUNTS.items():
                with self.subTest(leg=name):
                    mounts.add(mount)
                    pose = assembly_torso_with_servos.servo_location(torso_common.SERVO_CUTOUT_CONFIGS[mount])
                    leg = module.attach_leg(pose * servo.build_model(include_horns=False))
                    for part in leg.children[1:]:
                        horn = part.location * part.children[0].joints["horn_front"].location
                        self.assertGreater(horn.z_axis.direction.X, 0.70)
        self.assertEqual(mounts, set(torso_common.SERVO_CUTOUT_CONFIGS) - {"head"})

    def test_inclined_horns_seat_on_articulated_servo_cases(self):
        for module in (assembly_leg_left, assembly_leg_right):
            leg = module.attach_leg(servo.build_model(include_horns=False),
                                    coxa_angle=31, femur_angle=-20, tibia_angle=165)
            coxa, femur, tibia = leg.children
            for parent, child in ((coxa, femur), (femur, tibia)):
                case = child.location * child.children[0]
                for disk in parent.children[-2:]:
                    horn = parent.location * disk
                    self.assertLess(horn.distance_to(case), 1e-6)
                    self.assertLess((horn & case).volume, 1e-6)

    def test_femur_plate_joint_seats_on_bottom_bracket(self):
        for side in ("left", "right"):
            femur = assembly_femur.build_assembly(side)
            _, bottom, inclined = femur.children[:3]
            mount = bottom.joints["plate_mount"].location
            other = inclined.joints["plate_mount"].location
            self.assertLess((mount.position - other.position).length, 1e-06)
            self.assertGreater(
                mount.z_axis.direction.dot(other.z_axis.direction), 1 - 1e-06
            )
            self.assertLess(bottom.distance_to(inclined), 1e-05)
        fresh = bracket_bottom.build_bracket()
        self.assertAlmostEqual(
            fresh.joints["servo_mount"].location.position.Z, servo.FRONT_HOLE_Z_LOW
        )


class NiraBodyLayoutTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.body = assembly_torso.build_assembly()
        cls.parts = {part.label: part for part in cls.body.children}

    def test_layers_and_cover_follow_shared_mounting_elevations(self):
        for index in range(5):
            layer = self.parts[f"torso_layer_{index}"]
            if index == 4:
                # The locating frame extends 3 mm below the roof's seating plane.
                roof = next(child for child in layer.children if child.label == "torso_layer_4_roof")
                layer = layer.location * roof
            self.assertAlmostEqual(
                layer.bounding_box().min.Z,
                getattr(torso_layout, f"LAYER_{index}_BOTTOM"),
            )
        cover = self.parts["torso_layer_2_cover"]
        self.assertAlmostEqual(cover.bounding_box().min.Z, torso_layout.COVER_BOTTOM)
        for name in ("battery_left", "battery_right"):
            self.assertLess(self.parts[name].distance_to(cover), 1e-06)

    def test_body_toes_seat_on_plate_underside(self):
        plate = self.parts["torso_layer_0"]
        for i, (x, y) in enumerate(torso_layer_0.TOE_MOUNTING_POSITIONS):
            toe = self.parts[f"toe_{i}"]
            bounds = toe.bounding_box()
            self.assertAlmostEqual(bounds.center().X, x)
            self.assertAlmostEqual(bounds.center().Y, y)
            self.assertAlmostEqual(bounds.max.Z, plate.bounding_box().min.Z)
            self.assertLess(toe.distance_to(plate), 1e-06)
            overlap = toe & plate
            self.assertLess(overlap.volume if overlap else 0, 1e-06)

    def test_board_spacers_align_with_base_holes(self):
        plate = self.parts["torso_layer_0"]
        z = plate.bounding_box().center().Z
        for mount in board_layout.BOARD_MOUNTS:
            board = assembly_torso_with_servos.place_board(
                mount.module, mount.placement
            )
            for post in board.children[1:]:
                placed = board.location * post
                center = placed.bounding_box().center()
                probe = Pos(center.X, center.Y, z) * Cylinder(
                    mount.module.cfg.hole_diameter / 2 - 0.0001,
                    plate.bounding_box().size.Z,
                )
                overlap = probe & plate
                self.assertLess(
                    overlap.volume if overlap else 0, 1e-06, mount.module.__name__
                )
                self.assertLess(placed.distance_to(plate), 1e-06)

    def test_connection_spans_cheek_outer_faces(self):
        connection = foot_connection.build_model(foot_connection.build_surface())
        self.assertAlmostEqual(
            connection.bounding_box().size.X,
            foot_common.FOOT_SPACER_OVERALL_LENGTH + 2 * foot_common.THICKNESS,
        )


if __name__ == "__main__":
    unittest.main()
