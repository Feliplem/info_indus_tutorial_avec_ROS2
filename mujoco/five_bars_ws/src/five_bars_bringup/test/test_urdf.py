"""Teste la description URDF du système 5 barres (five_bars.urdf.xacro).

L'URDF est vérifié de deux façons :
  * contre geometry.yaml, la source unique des cotes et des limites ;
  * contre la simulation MuJoCo, prise comme référence : pour des angles (q1, q4)
    donnés, MuJoCo ferme la chaîne et fournit les angles des pivots passifs A2 et A4.
    Avec ces angles, les deux repères A3 de l'URDF (vu de link2 et vu de link3)
    doivent tomber au même point, et le stylo doit être là où MuJoCo le place.
    C'est ce qui garantit que RViz affiche le robot simulé, chaîne fermée.
"""
import math
import subprocess
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from five_bars_mujoco.sim import FiveBarsSim

SHARE = Path(get_package_share_directory("five_bars_description"))
XACRO_FILE = SHARE / "urdf" / "five_bars.urdf.xacro"
GEOMETRY_FILE = SHARE / "config" / "geometry.yaml"

EXPECTED_LINKS = {"base", "link1", "link2", "link3", "link4", "A3_link2", "A3_link3", "pen_tip"}
# Liaison -> (parent, enfant, type). link3 est rattaché à link4, pas à link2 : la boucle est ouverte en A3.
EXPECTED_JOINTS = {
    "joint_q1": ("base", "link1", "revolute"),
    "joint_A2": ("link1", "link2", "continuous"),
    "joint_q4": ("base", "link4", "revolute"),
    "joint_A4": ("link4", "link3", "continuous"),
    "A3_link2_fixed": ("link2", "A3_link2", "fixed"),
    "A3_link3_fixed": ("link3", "A3_link3", "fixed"),
    "pen_fixed": ("link2", "pen_tip", "fixed"),
}
# Configurations de test (degrés), dans les limites des moteurs et loin des singularités.
Q_GRID_DEG = [(q1, q4) for q1 in (90.0, 110.0, 130.0, 150.0) for q4 in (20.0, 40.0, 60.0, 80.0)]
POS_TOL = 1e-6  # m : 1 µm, les deux modèles doivent coïncider au calcul près


def run_xacro(ros2_control: bool) -> ET.Element:
    """Génère l'URDF comme le font les fichiers de lancement, et renvoie sa racine XML."""
    urdf = subprocess.run(
        ["xacro", str(XACRO_FILE), f"ros2_control:={str(ros2_control).lower()}"],
        check=True, capture_output=True, text=True).stdout
    return ET.fromstring(urdf)


def vector(element, attribute, default="0 0 0"):
    if element is None:
        return np.array([float(v) for v in default.split()])
    return np.array([float(v) for v in element.get(attribute, default).split()])


def rotation_rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]])


def rotation_axis(axis, angle):
    """Rotation d'un angle autour d'un axe unitaire (formule de Rodrigues)."""
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def link_position(robot: ET.Element, link: str, angles: dict) -> np.ndarray:
    """Position de l'origine d'un corps dans le repère base, calculée avec les seules balises de l'URDF."""
    joints = {j.find("child").get("link"): j for j in robot.findall("joint")}
    chain = []
    while link in joints:  # on remonte l'arbre jusqu'à la racine
        chain.append(joints[link])
        link = joints[link].find("parent").get("link")
    transform = np.eye(4)
    for joint in reversed(chain):
        origin = joint.find("origin")
        step = np.eye(4)
        step[:3, :3] = rotation_rpy(*vector(origin, "rpy"))
        step[:3, 3] = vector(origin, "xyz")
        if joint.get("type") in ("revolute", "continuous"):
            motion = np.eye(4)
            axis = vector(joint.find("axis"), "xyz", "1 0 0")
            motion[:3, :3] = rotation_axis(axis / np.linalg.norm(axis), angles[joint.get("name")])
            step = step @ motion
        transform = transform @ step
    return transform[:3, 3]


class TestUrdf(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.config = yaml.safe_load(GEOMETRY_FILE.read_text(encoding="utf-8"))
        cls.robot = run_xacro(ros2_control=False)
        cls.joints = {j.get("name"): j for j in cls.robot.findall("joint")}

    def origin_xyz(self, joint):
        return vector(self.joints[joint].find("origin"), "xyz")

    def test_xacro_generates_with_and_without_ros2_control(self):
        for ros2_control in (False, True):
            with self.subTest(ros2_control=ros2_control):
                robot = run_xacro(ros2_control)
                self.assertEqual(robot.get("name"), "five_bars")
                self.assertEqual(len(robot.findall("ros2_control")), int(ros2_control))

    def test_links_and_joints_form_the_expected_tree(self):
        self.assertEqual({link.get("name") for link in self.robot.findall("link")}, EXPECTED_LINKS)
        found = {name: (j.find("parent").get("link"), j.find("child").get("link"), j.get("type"))
                 for name, j in self.joints.items()}
        self.assertEqual(found, EXPECTED_JOINTS)

    def test_dimensions_match_geometry_yaml(self):
        g = self.config["geometry"]
        expected = {
            "joint_q1": (0.0, 0.0),
            "joint_q4": (g["l0"], 0.0),  # A5 sur l'axe x0, à l0 de A1
            "joint_A2": (g["l1"], 0.0),
            "joint_A4": (g["l4"], 0.0),
            "A3_link2_fixed": (g["l2"], 0.0),
            "A3_link3_fixed": (g["l3"], 0.0),
            "pen_fixed": (g["l2"] + g["pen_dx"], g["pen_dy"]),
        }
        for joint, xy in expected.items():
            with self.subTest(joint=joint):
                np.testing.assert_allclose(self.origin_xyz(joint)[:2], xy, atol=1e-9)

    def test_motor_limits_match_geometry_yaml(self):
        for joint, name in (("joint_q1", "q1"), ("joint_q4", "q4")):
            with self.subTest(joint=joint):
                limit = self.joints[joint].find("limit")
                low, high = self.config["limits"][name]
                self.assertAlmostEqual(float(limit.get("lower")), low, delta=1e-9)
                self.assertAlmostEqual(float(limit.get("upper")), high, delta=1e-9)

    def test_ros2_control_drives_only_the_two_motors(self):
        """Seuls q1 et q4 sont motorisés : A2 et A4 ne sont ni commandés ni mesurés."""
        hardware = run_xacro(ros2_control=True).find("ros2_control")
        joints = {j.get("name"): j for j in hardware.findall("joint")}
        self.assertEqual(set(joints), {"joint_q1", "joint_q4"})
        for joint, name in (("joint_q1", "q1"), ("joint_q4", "q4")):
            with self.subTest(joint=joint):
                command = joints[joint].find("command_interface")
                self.assertEqual(command.get("name"), "position")
                bounds = {p.get("name"): float(p.text) for p in command.findall("param")}
                low, high = self.config["limits"][name]
                self.assertAlmostEqual(bounds["min"], low, delta=1e-9)
                self.assertAlmostEqual(bounds["max"], high, delta=1e-9)

    def test_chain_closes_at_a3_with_angles_from_simulation(self):
        sim = FiveBarsSim()
        for q1_deg, q4_deg in Q_GRID_DEG:
            with self.subTest(q1=q1_deg, q4=q4_deg):
                sim.reset()
                self.assertTrue(sim.solve_closure(math.radians(q1_deg), math.radians(q4_deg)),
                                "la simulation ne peut pas fermer la chaîne")
                angles = sim.joint_positions()
                a3_left = link_position(self.robot, "A3_link2", angles)
                a3_right = link_position(self.robot, "A3_link3", angles)
                self.assertLess(np.linalg.norm(a3_left[:2] - a3_right[:2]), POS_TOL,
                                "dans l'URDF, link2 et link3 ne se rejoignent pas en A3")

    def test_pen_is_where_the_simulation_puts_it(self):
        sim = FiveBarsSim()
        for q1_deg, q4_deg in Q_GRID_DEG:
            with self.subTest(q1=q1_deg, q4=q4_deg):
                sim.reset()
                self.assertTrue(sim.solve_closure(math.radians(q1_deg), math.radians(q4_deg)))
                pen = link_position(self.robot, "pen_tip", sim.joint_positions())
                np.testing.assert_allclose(pen[:2], sim.pen_position()[:2], atol=POS_TOL)


if __name__ == "__main__":
    unittest.main(verbosity=2)
