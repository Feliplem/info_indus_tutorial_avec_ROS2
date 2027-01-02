"""Teste le calcul de l'écart entre le dessin demandé et le tracé du stylo.

Les tracés sont fabriqués à la main : l'écart attendu est donc connu d'avance.
Une position est un triplet (t, x, y), en secondes et en mètres.
"""
import itertools
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from five_bars_kinematics import Geometry, inverse_kinematics
from five_bars_mujoco.sim import FiveBarsSim

from five_bars_trace.trace import (
    ESTIMATED, KINDS, REQUESTED, SIMULATED,
    arrival_errors, path_errors, pen_tolerance, pen_zone, read_trace, write_trace)

CALC_TOL = 1e-9  # m, seuls les arrondis sont admis
READ_TOL = 1e-12  # même seuil que pour la lecture des dessins
SIM_TOL = 1e-6   # m, écart admis avec la simulation

INTERVAL = 1.0  # s
# Trois points envoyés à t = 1, 2 et 3 s : 10 mm vers la droite, puis 10 mm vers le haut.
TARGETS = [(1.0, 0.050, 0.150), (2.0, 0.060, 0.150), (3.0, 0.060, 0.160)]
# Stylo parfait : il rejoint chaque point en passant par le milieu du segment.
PERFECT = [
    (0.5, 0.073, 0.202), (1.5, 0.050, 0.150), (1.9, 0.050, 0.150),
    (2.1, 0.055, 0.150), (2.9, 0.060, 0.150),
    (3.1, 0.060, 0.155), (3.9, 0.060, 0.160),
]
# Centre de la zone de dessin, un de ses coins, et un point proche de la limite de q4.
TOLERANCE_POINTS = [(0.050, 0.150), (0.080, 0.130), (0.110, 0.165)]
CLOSURE_STEPS = 20  # étapes entre la position de repos et la position voulue


def moved(samples, index, dx, dy):
    """Copie de samples où une seule position est décalée de (dx, dy)."""
    result = list(samples)
    t, x, y = result[index]
    result[index] = (t, x + dx, y + dy)
    return result


class TestTrace(unittest.TestCase):

    def assert_errors(self, errors, expected):
        self.assertEqual(len(errors), len(expected), f"écarts : {errors}")
        for error, value in zip(errors, expected):
            self.assertAlmostEqual(error, value, delta=CALC_TOL)

    # --- Écart à chaque point -------------------------------------------------------------

    def test_perfect_trace_has_no_error(self):
        self.assert_errors(arrival_errors(TARGETS, PERFECT, INTERVAL), [0.0, 0.0, 0.0])

    def test_shifted_trace_is_detected(self):
        # Décalage de 1,2 mm en x et 1,6 mm en y : la distance est de 2 mm.
        shifted = [(t, x + 0.0012, y + 0.0016) for t, x, y in PERFECT]
        self.assert_errors(arrival_errors(TARGETS, shifted, INTERVAL), [0.002, 0.002, 0.002])

    def test_only_the_last_position_before_the_next_point_counts(self):
        # Le stylo passe sur le 2e point, puis s'en éloigne de 3 mm avant l'envoi du 3e.
        samples = PERFECT[:4] + [(2.5, 0.060, 0.150), (2.9, 0.063, 0.150)] + PERFECT[5:]
        self.assert_errors(arrival_errors(TARGETS, samples, INTERVAL), [0.0, 0.003, 0.0])

    def test_movement_after_the_drawing_is_ignored(self):
        # Le robot est déplacé 2 s après le dernier point : le dessin était fini.
        samples = PERFECT + [(5.0, 0.073, 0.202)]
        self.assert_errors(arrival_errors(TARGETS, samples, INTERVAL), [0.0, 0.0, 0.0])

    def test_missing_measurement_is_refused(self):
        # Sans mesure pour un point, l'écart est inconnu : il ne doit pas valoir 0.
        for number, (start, end) in enumerate([(1.0, 2.0), (2.0, 3.0), (3.0, 4.0)], start=1):
            with self.subTest(point=number):
                samples = [s for s in PERFECT if not start <= s[0] < end]
                with self.assertRaisesRegex(ValueError, rf"point {number}\b"):
                    arrival_errors(TARGETS, samples, INTERVAL)

    # --- Écart pendant le trajet ----------------------------------------------------------

    def test_path_error_is_the_distance_to_the_segment(self):
        self.assertAlmostEqual(max(path_errors(TARGETS, PERFECT)), 0.0, delta=CALC_TOL)
        cases = {
            "1 mm à côté du 1er segment": (3, 0.0, 0.001, 0.001),
            "1 mm à côté du 2e segment": (5, 0.001, 0.0, 0.001),
            "2 mm trop loin": (4, 0.002, 0.0, 0.002),
        }
        for name, (index, dx, dy, expected) in cases.items():
            with self.subTest(case=name):
                errors = path_errors(TARGETS, moved(PERFECT, index, dx, dy))
                self.assertAlmostEqual(max(errors), expected, delta=CALC_TOL)

    def test_repeated_point_is_accepted(self):
        # Même point envoyé deux fois : le segment a une longueur nulle.
        targets = [(1.0, 0.050, 0.150), (2.0, 0.050, 0.150)]
        samples = [(1.9, 0.050, 0.150), (2.9, 0.050, 0.151)]
        self.assertAlmostEqual(max(path_errors(targets, samples)), 0.001, delta=CALC_TOL)

    # --- Tolérance due aux angles ---------------------------------------------------------

    def test_tolerance_matches_the_simulation(self):
        """La simulation décale les deux bras et donne le déplacement du stylo."""
        share = Path(get_package_share_directory("five_bars_description"))
        config = yaml.safe_load((share / "config" / "geometry.yaml").read_text(encoding="utf-8"))
        g = config["geometry"]
        geometry = Geometry(
            g["l0"], g["l1"], g["l2"], g["l3"], g["l4"], g["pen_dx"], g["pen_dy"])
        sim = FiveBarsSim()

        def pen(q1, q4):
            # Depuis le repos, on avance par étapes : un grand saut peut refermer les
            # avant-bras du mauvais côté.
            sim.reset()
            start = sim.actuated_positions()
            for step in np.linspace(0.0, 1.0, CLOSURE_STEPS + 1):
                angles = start + step * (np.array([q1, q4]) - start)
                self.assertTrue(sim.solve_closure(*angles), "la chaîne ne se ferme pas")
            return sim.pen_position()[:2]

        for (x, y), degrees in itertools.product(TOLERANCE_POINTS, (0.15, 1.0)):
            with self.subTest(point=(x, y), degrees=degrees):
                error = math.radians(degrees)
                q1, q4 = inverse_kinematics(x, y, geometry)
                start = pen(q1, q4)
                expected = max(
                    math.dist(start, pen(q1 + i * error, q4 + j * error))
                    for i, j in itertools.product((-1, 0, 1), repeat=2))
                self.assertAlmostEqual(
                    pen_tolerance(x, y, error, geometry), expected, delta=SIM_TOL)

                # Zone dessinée sur le graphe : les 4 cas extrêmes, dans l'ordre du contour
                corners = pen_zone(x, y, error, geometry)
                signs = ((-1, -1), (1, -1), (1, 1), (-1, 1))
                self.assertEqual(len(corners), len(signs))
                for corner, (i, j) in zip(corners, signs):
                    self.assertLess(
                        math.dist(corner, pen(q1 + i * error, q4 + j * error)), SIM_TOL)

    def test_tolerance_of_an_unreachable_point_is_refused(self):
        geometry = Geometry(0.13798, 0.080, 0.157, 0.147, 0.079, -0.016, 0.021)
        with self.assertRaisesRegex(ValueError, "inatteignable"):
            pen_tolerance(0.5, 0.5, 0.01, geometry)

    # --- Fichier CSV ----------------------------------------------------------------------

    def csv_path(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        return Path(folder.name) / "trace.csv"

    def test_trace_is_read_as_it_was_written(self):
        # 1/3 et 0.1/3 : un fichier qui arrondit les nombres serait détecté.
        samples = PERFECT + [(4 + 1 / 3, 0.1 / 3, 0.15 + 0.1 / 3)]
        cases = {
            "simulation": {REQUESTED: TARGETS, ESTIMATED: samples, SIMULATED: PERFECT[:3]},
            "robot réel, sans position simulée": {REQUESTED: TARGETS, ESTIMATED: samples},
        }
        for name, trace in cases.items():
            with self.subTest(case=name):
                path = self.csv_path()
                write_trace(path, trace)
                result = read_trace(path)
                self.assertEqual(set(result), set(KINDS))
                for kind in KINDS:
                    expected = trace.get(kind, [])
                    self.assertEqual(len(result[kind]), len(expected), kind)
                    for position, reference in zip(result[kind], expected):
                        for value, target in zip(position, reference):
                            self.assertAlmostEqual(value, target, delta=READ_TOL)

    def test_invalid_file_is_refused(self):
        path = self.csv_path()
        write_trace(path, {REQUESTED: TARGETS})
        valid = path.read_text(encoding="utf-8")
        cases = {
            "fichier vide": "",
            "autre fichier": "a,b\n1,2\n",
            "origine inconnue": valid.replace(REQUESTED, "autre"),
            "ligne incomplète": valid.rstrip().rsplit(",", 1)[0] + "\n",
            "texte à la place d'un nombre": valid.replace("0.16", "abc"),
        }
        for name, text in cases.items():
            with self.subTest(case=name):
                self.assertNotEqual(text, valid)
                path.write_text(text, encoding="utf-8")
                with self.assertRaises(ValueError):
                    read_trace(path)


if __name__ == "__main__":
    unittest.main(verbosity=2)
