"""HLS3950M interfaces shared by the fitted robot and detailed single-part model."""

import unittest

from common import bracket_bottom, bracket_inclined, bracket_side, bracket_u_shape, servo_feetech_hls3950m as servo


class ServoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.models = [servo.build_model(detail) for detail in ("simplified", "detailed")]

    def test_envelope_and_seating_frames(self):
        simple, detailed = self.models
        self.assertGreater(len(detailed.faces()), len(simple.faces()))
        self.assertEqual(set(simple.joints), {
            "rotation", "mount_front", "mount_rear", "mount_side", "mount_bottom",
            "horn_front", "horn_rear", "connector_1", "connector_2",
        })
        for part in self.models:
            self.assertTrue(part.is_valid)
            self.assertEqual(len(part.solids()), 1)
            bounds = part.bounding_box()
            for actual, expected in zip(bounds.size, (24.72, 37.0, 45.22)):
                self.assertAlmostEqual(actual, expected, places=5)
            for name, joint in simple.joints.items():
                self.assertEqual(joint.location, part.joints[name].location)
            for name, y in (("rotation", -4.25), ("horn_front", -4.25), ("horn_rear", 32.75)):
                centre = part.joints[name].location.position
                self.assertAlmostEqual(centre.Y, y)
                self.assertAlmostEqual(centre.Z, 35.0)

    def test_horns_and_m3_bores(self):
        for build, thickness, bore in (
            (servo.build_front_horn, 4.5, 1.6), (servo.build_rear_horn, 3.1, 3.025),
        ):
            horn = build(detailed=True)
            self.assertAlmostEqual(horn.bounding_box().size.Y, thickness, places=5)
            self.assertAlmostEqual(horn.bounding_box().size.X, 19.95, places=5)
            y = -3.85 if build == servo.build_front_horn else 32.35
            for part in self.models:
                self.assertFalse(part.is_inside((bore - 0.05, y, 35)))
                self.assertTrue(part.is_inside((bore + 0.05, y, 35)))
                for x, z in ((7, 35), (-7, 35), (0, 28), (0, 42)):
                    self.assertFalse(part.is_inside((x + 1.45, y, z)))
                    self.assertTrue(part.is_inside((x + 1.55, y, z)))

    def test_u_bracket_uses_three_horn_threads_per_ear(self):
        bracket = bracket_u_shape.build_bracket()
        self.assertTrue(bracket.is_valid)
        self.assertEqual(len(bracket.solids()), 1)
        for x in (-19.5, 19.5):
            self.assertFalse(bracket.is_inside((x, 0, -29.5)))
            self.assertFalse(bracket.is_inside((x, 0, -33.5)))
            self.assertTrue(bracket.is_inside((x, 7, -33.5)))
            self.assertFalse(bracket.is_inside((x, 9.9, -33.5)))
            for y, z in ((-7, -29.5), (7, -29.5), (0, -22.5)):
                self.assertFalse(bracket.is_inside((x, y + 1.55, z)))
                self.assertTrue(bracket.is_inside((x, y + 1.65, z)))

        self.assertAlmostEqual(bracket.joints["fixed"].location.position.Z, -29.5)
        self.assertFalse(bracket.is_inside((0, 0, 1)))
        for x in (-10, 10):
            self.assertTrue(bracket.is_inside((x, 0, 1)))

    def test_inclined_ears_clear_m3_screws_and_seat_both_horn_orientations(self):
        bracket = bracket_inclined.build_bracket()
        self.assertTrue(bracket.is_valid)
        self.assertEqual(len(bracket.solids()), 1)
        for x in (-19.5, 19.5):
            for y, z in ((-7, 12.5), (7, 12.5), (0, 5.5), (0, 19.5)):
                self.assertFalse(bracket.is_inside((x, y + 1.55, z)))
                self.assertTrue(bracket.is_inside((x, y + 1.65, z)))
        for front_at_mount in (True, False):
            for disk in servo.bracket_horns(bracket, front_at_mount=front_at_mount):
                self.assertAlmostEqual(bracket.distance_to(disk), 0)
                self.assertAlmostEqual((bracket & disk).volume, 0)

    def test_sockets_and_optional_cable_envelopes(self):
        for detail in ("simplified", "detailed"):
            part = servo.build_model(detail)
            for name in ("connector_1", "connector_2"):
                plug = servo.build_plug(cable_clearance=10)
                part.joints[name].connect_to(plug.joints["socket"])
                self.assertAlmostEqual(plug.bounding_box().max.Y, 46.5)
                self.assertAlmostEqual((part & plug).volume, 0)
                x = part.joints[name].location.position.X
                for dx in (-2.54, 0, 2.54):
                    self.assertEqual(part.is_inside((x + dx, 29.5, 21.4)), detail == "detailed")

    def test_brackets_seat_without_penetration(self):
        for name, module in (("mount_side", bracket_side), ("mount_bottom", bracket_bottom)):
            part = servo.build_model("detailed")
            bracket = module.build_bracket()
            part.joints[name].connect_to(bracket.joints["servo_mount"])
            self.assertAlmostEqual(part.distance_to(bracket), 0)
            self.assertAlmostEqual((part & bracket).volume, 0)

    def test_independent_instances_and_invalid_detail(self):
        first = servo.build_model()
        first.label = "changed"
        self.assertNotEqual(first.label, servo.build_model().label)
        with self.assertRaises(ValueError):
            servo.build_model("unknown")
