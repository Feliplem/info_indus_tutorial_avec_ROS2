"""Teste la conversion entre les angles du modèle et les positions des moteurs AX-12A.

Un AX-12A reçoit une position entière de 0 à 1023, qui couvre 300° (documentation ROBOTIS).
Le modèle utilise q1 et q4 en radians, mesurés par rapport à l'axe x0.
La calibration (position lue quand le bras est sur x0, sens de rotation) est à mesurer sur le robot :
les tests utilisent donc des calibrations d'exemple.
"""
import math
import unittest
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

from five_bars_dynamixel.conversion import Calibration, angle_to_position, position_to_angle

TICK = math.radians(300.0) / 1023  # un pas de position de l'AX-12A, en radians (environ 0,29°)
# Calibration d'exemple : bras sur x0 quand le moteur est à 205, angles croissants avec la position.
EXAMPLE = Calibration(zero_position=205, direction=1)


def joint_limits():
    share = Path(get_package_share_directory("five_bars_description"))
    config = yaml.safe_load((share / "config" / "geometry.yaml").read_text(encoding="utf-8"))
    return config["limits"]


class TestConversion(unittest.TestCase):

    def test_arm_on_x0_gives_the_zero_position(self):
        self.assertEqual(angle_to_position(0.0, EXAMPLE), 205)
        self.assertAlmostEqual(position_to_angle(205, EXAMPLE), 0.0)

    def test_one_step_is_about_0_29_degree(self):
        step = position_to_angle(206, EXAMPLE) - position_to_angle(205, EXAMPLE)
        self.assertAlmostEqual(math.degrees(step), 0.293, places=3)

    def test_90_degrees_is_307_steps(self):
        self.assertEqual(angle_to_position(math.radians(90), EXAMPLE), 205 + 307)

    def test_reversed_motor_turns_the_other_way(self):
        reversed_motor = Calibration(zero_position=900, direction=-1)
        self.assertEqual(angle_to_position(math.radians(90), reversed_motor), 900 - 307)
        self.assertAlmostEqual(position_to_angle(900 - 307, reversed_motor), math.radians(90), delta=TICK)

    def test_round_trip_error_is_less_than_half_a_step(self):
        for degrees in range(0, 181, 5):
            with self.subTest(angle=degrees):
                q = math.radians(degrees)
                back = position_to_angle(angle_to_position(q, EXAMPLE), EXAMPLE)
                self.assertLessEqual(abs(back - q), TICK / 2 + 1e-12)

    def test_angle_outside_motor_range_is_refused(self):
        for degrees in (-61.0, 241.0):  # positions -3 et 1027 : hors de 0..1023
            with self.subTest(angle=degrees):
                with self.assertRaises(ValueError):
                    angle_to_position(math.radians(degrees), EXAMPLE)

    def test_position_outside_motor_range_is_refused(self):
        for position in (-1, 1024):
            with self.subTest(position=position):
                with self.assertRaises(ValueError):
                    position_to_angle(position, EXAMPLE)

    def test_joint_limits_fit_in_the_motor_range(self):
        """Les débattements de q1 et q4 (geometry.yaml) tiennent dans les 300° du moteur."""
        limits = joint_limits()
        for name in ("q1", "q4"):
            low, high = limits[name]
            with self.subTest(joint=name):
                self.assertLess(high - low, math.radians(300.0))
                angle_to_position(low, EXAMPLE)
                angle_to_position(high, EXAMPLE)


if __name__ == "__main__":
    unittest.main(verbosity=2)
