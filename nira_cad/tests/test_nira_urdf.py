"""Compare articulated URDF mesh placement with the actual Nira CAD joints.

Requires the CAD virtualenv and a sourced ROS environment (for xacro).
"""

import importlib.util
import os
from pathlib import Path
import sys
import unittest
import numpy as np
from scipy.spatial.transform import Rotation

CAD = Path(__file__).resolve().parents[1]
MESH_DIR = Path(os.environ.get("NIRA_MESH_DIR", CAD.parent / "nira_description/meshes/nira"))
sys.path.insert(0, str(CAD))
spec = importlib.util.spec_from_file_location(
    "description_checks", CAD.parent / "nira_description/test/test_nira_urdf.py"
)
description = importlib.util.module_from_spec(spec)
spec.loader.exec_module(description)
from robot_nira import assembly_coxa, assembly_femur, assembly_head, assembly_torso_with_servos
from robot_nira import assembly_complete, assembly_tibia
from robot_nira import assembly_leg_left, assembly_leg_right, torso_common
from common import servo_feetech_hls3950m


def transform(element):
    matrix = np.eye(4)
    if element is not None:
        matrix[:3, 3] = np.fromstring(element.get("xyz", "0 0 0"), sep=" ")
        matrix[:3, :3] = Rotation.from_euler(
            "xyz", np.fromstring(element.get("rpy", "0 0 0"), sep=" ")
        ).as_matrix()
    return matrix


def cad_transform(location):
    matrix = np.eye(4)
    tr = location.wrapped.Transformation()
    matrix[:3, :3] = [[tr.Value(i, j) for j in range(1, 4)] for i in range(1, 4)]
    matrix[:3, 3] = [tr.Value(i, 4) / 1000 for i in range(1, 4)]
    return matrix


def link_transforms(model, angle):
    frames = {"base_link": np.eye(4)}
    pending = list(model.findall("joint"))
    while pending:
        for joint in pending[:]:
            parent = joint.find("parent").get("link")
            if parent not in frames:
                continue
            rotation = np.eye(4)
            if joint.get("type") == "revolute":
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                rotation[:3, :3] = Rotation.from_rotvec(
                    axis * np.deg2rad(angle)
                ).as_matrix()
            frames[joint.find("child").get("link")] = (
                frames[parent] @ transform(joint.find("origin")) @ rotation
            )
            pending.remove(joint)
    return frames


class NiraCadDescriptionTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.model = description.expand(True)
        cls.servo = servo_feetech_hls3950m.build_model(include_horns=False)
        cls.coxa = assembly_coxa.build_assembly("right")
        cls.head = assembly_head.build_assembly()

    def assert_mesh_placement(self, name, part, frames):
        visual = self.model.find(f"link[@name='{name}']/visual/origin")
        np.testing.assert_allclose(
            frames[name] @ transform(visual), cad_transform(part.location), atol=1e-09
        )

    @staticmethod
    def mesh_vertices(name):
        triangle = np.dtype(
            [("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")]
        )
        path = MESH_DIR / f"assembly_{name}.stl"
        count = int(np.fromfile(path, dtype="<u4", offset=80, count=1)[0])
        if count == 0 or path.stat().st_size != 84 + count * triangle.itemsize:
            raise ValueError(f"Invalid binary STL: {path}")
        return np.fromfile(path, dtype=triangle, offset=84)["vertices"].reshape(-1, 3)

    def test_mesh_inventory_and_scale(self):
        names = {"torso_servo", "head"}
        names.update(f"{segment}_{side}" for side in ("left", "right")
                     for segment in ("coxa", "femur", "tibia"))
        expected = {f"package://nira_description/meshes/nira/assembly_{name}.stl" for name in names}
        meshes = self.model.findall("link/visual/geometry/mesh")
        self.assertEqual({mesh.get("filename") for mesh in meshes}, expected)
        for mesh in meshes:
            self.assertEqual(mesh.get("scale"), "0.001 0.001 0.001")
        yaw = self.model.find("link[@name='head_yaw_link']/visual/geometry/mesh")
        self.assertEqual(Path(yaw.get("filename")).stem, "assembly_coxa_right")
        self.assertTrue(np.isfinite(self.mesh_vertices("complete")).all())

    def test_inclined_brackets_carry_horns_and_cases_do_not(self):
        for side in ("left", "right"):
            for name, builder, joint in (
                ("coxa", assembly_coxa, "coxa_to_femur_fixed"),
                ("femur", assembly_femur, "femur_to_tibia_fixed"),
            ):
                part = builder.build_assembly(side)
                mount = cad_transform(part.joints[joint].location)
                vertices = self.mesh_vertices(f"{name}_{side}")
                local = (vertices - 1000 * mount[:3, 3]) @ mount[:3, :3]
                for z in (0, 37):
                    with self.subTest(side=side, part=name, face=z):
                        face = local[abs(local[:, 2] - z) < 0.001, :2]
                        for centre in ((7, 0), (0, 7), (-7, 0), (0, -7)):
                            radii = np.linalg.norm(face - centre, axis=1)
                            for radius in (1.5, 1.6):
                                self.assertGreater(np.count_nonzero(abs(radii - radius) < 0.001), 20)
        for name in ("head", "femur_left", "femur_right", "tibia_left", "tibia_right"):
            vertices = self.mesh_vertices(name)
            for y in (-4.25, 32.75):
                face = vertices[abs(vertices[:, 1] - y) < 0.001]
                radii = np.hypot(face[:, 0], face[:, 2] - 35)
                self.assertFalse(np.any(abs(radii - 9.975) < 0.001), name)

    def test_torso_horns_move_with_bracket_bores(self):
        # A correct link transform alone cannot detect disks baked into the torso STL.
        torso = self.mesh_vertices("torso_servo")
        meshes = {side: self.mesh_vertices(f"coxa_{side}") for side in ("left", "right")}
        for joint in self.model.findall("joint"):
            if not joint.get("name").endswith(("_coxa_joint", "head_yaw_joint")):
                continue
            link = joint.find("child").get("link")
            pivot = transform(joint.find("origin"))
            visual = transform(self.model.find(f"link[@name='{link}']/visual/origin"))
            side = "left" if link.startswith("left_") else "right"
            moving = meshes[side] @ visual[:3, :3].T + 1000 * visual[:3, 3]
            fixed = (torso - 1000 * pivot[:3, 3]) @ pivot[:3, :3]
            for z in (0, 37):
                with self.subTest(link=link, face=z):
                    face = fixed[abs(fixed[:, 2] - z) < 0.001, :2]
                    radii = np.linalg.norm(face, axis=1)
                    self.assertFalse(np.any(abs(radii - 9.975) < 0.001))
                    # The moving link must contain both concentric bore edges at
                    # every screw, so they remain aligned at any joint angle.
                    face = moving[abs(moving[:, 2] - z) < 0.001, :2]
                    for centre in ((7, 0), (0, 7), (0, -7)):
                        radii = np.linalg.norm(face - centre, axis=1)
                        for radius in (1.5, 1.6):
                            self.assertGreater(np.count_nonzero(abs(radii - radius) < 0.001), 20)

    def test_exported_mesh_bounds_match_cad(self):
        parts = {"head": self.head}
        for side in ("left", "right"):
            parts[f"coxa_{side}"] = assembly_coxa.build_assembly(side)
            parts[f"femur_{side}"] = assembly_femur.build_assembly(side)
            parts[f"tibia_{side}"] = assembly_tibia.build_assembly(side)
        for name, part in parts.items():
            with self.subTest(part=name):
                vertices = self.mesh_vertices(name)
                bounds = (part.location.inverse() * part).bounding_box()
                np.testing.assert_allclose(
                    vertices.min(axis=0), tuple(bounds.min), atol=0.1
                )
                np.testing.assert_allclose(
                    vertices.max(axis=0), tuple(bounds.max), atol=0.1
                )

    def test_zero_and_articulated_meshes_match_cad(self):
        for angle in (0, 12):
            frames = link_transforms(self.model, angle)
            for module in (assembly_leg_left, assembly_leg_right):
                for prefix, mount in module.MOUNTS.items():
                    with self.subTest(angle=angle, leg=prefix):
                        servo = assembly_torso_with_servos.servo_location(
                            torso_common.SERVO_CUTOUT_CONFIGS[mount]
                        ) * self.servo
                        leg = module.attach_leg(
                            servo, coxa_angle=angle, femur_angle=-angle, tibia_angle=180 + angle
                        )
                        for segment, part in zip(("coxa", "femur", "tibia"), leg.children, strict=True):
                            link = f"{prefix}_{segment}_link"
                            self.assert_mesh_placement(link, part, frames)
                            mesh = self.model.find(f"link[@name='{link}']/visual/geometry/mesh")
                            side = prefix.split("_")[0]
                            self.assertEqual(Path(mesh.get("filename")).stem, f"assembly_{segment}_{side}")
                        tibia = leg.children[2]
                        foot = tibia.children[1]
                        toe = foot.children[1]
                        np.testing.assert_allclose(
                            frames[f"{prefix}_foot"],
                            cad_transform(
                                tibia.location * foot.location * toe.location
                            ),
                            atol=1e-09,
                        )
            servo = (
                assembly_torso_with_servos.servo_location(
                    torso_common.SERVO_CUTOUT_CONFIGS["head"]
                )
                * self.servo
            )
            assembly_complete.attach_head(servo, self.coxa, self.head, angle, -60 + angle)
            self.assert_mesh_placement("head_yaw_link", self.coxa, frames)
            self.assert_mesh_placement("head_pitch_link", self.head, frames)


if __name__ == "__main__":
    unittest.main()
