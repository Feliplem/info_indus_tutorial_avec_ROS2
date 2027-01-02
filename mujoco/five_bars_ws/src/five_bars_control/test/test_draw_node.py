"""Teste le nœud five_bars_draw, sans robot ni simulation.

Le nœud lit un dessin, vérifie tous les points, puis les publie sur /five_bars/pen_target.

Ce que les tests attendent du nœud :
- exécutable five_bars_draw_node ;
- paramètres geometry et limits (comme five_bars_control), drawing (chemin du fichier),
  max_spacing (m, 0.010 par défaut) et interval (s, 1.0 par défaut) ;
- il attend d'être relié aux nœuds de la liste wait_for (five_bars_control par défaut) ;
- il publie le premier point un intervalle plus tard, puis un point par intervalle, et se
  termine avec le code 0 ;
- un refus donne un code différent de 0, « Dessin invalide » et la raison, sans rien publier ;
- pour chaque point : inatteignable, hors limites, collision, puis MGI incohérent.
"""
import math
import os
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Float64MultiArray

# Réseau ROS2 à part (87 est pris par test_control_node.py).
os.environ["ROS_DOMAIN_ID"] = "88"
os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"

DRAWINGS = Path(__file__).resolve().parents[1] / "drawings"
TIMEOUT = 60.0      # s
FAST = 0.1          # s, intervalle des tests qui ne mesurent pas le rythme
JITTER = 0.020      # s, écart admis sur chaque intervalle entre deux envois
RECEPTION_TOL = 0.2  # s, écart admis sur la durée totale mesurée à la réception
SPACING = 0.010     # m, espacement maximal par défaut
NO_SPLIT = 1.0      # m, aucun segment n'est découpé
READ_TOL = 1e-12    # m
GEOM_TOL = 1e-9     # m

SQUARE = [(0.035, 0.135), (0.065, 0.135), (0.065, 0.165), (0.035, 0.165), (0.035, 0.135)]
CIRCLE = [(0.05 + 0.015 * math.cos(math.radians(10 * (k % 36))),
           0.15 + 0.015 * math.sin(math.radians(10 * (k % 36)))) for k in range(37)]
# Longueurs : 45, 36 et 50 mm.
LINES = {
    "horizontale": [(0.030, 0.150), (0.075, 0.150)],
    "verticale": [(0.050, 0.132), (0.050, 0.168)],
    "oblique": [(0.030, 0.135), (0.070, 0.165)],
}
SHORT_SEGMENT = [(0.050, 0.150), (0.058, 0.150)]  # 8 mm

SYNTAX_ERRORS = {
    "crochet manquant": "points:\n  - [0.05, 0.15\n  - [0.06, 0.15]\n",
    "accolade manquante": "{points: [[0.05, 0.15], [0.06, 0.15]]\n",
    "crochet en trop": "points:\n  - [0.05, 0.15]]\n",
}
BAD_STRUCTURES = {
    "fichier vide": "",
    "clé « points » absente": "dessin:\n  - [0.05, 0.15]\n",
    "liste vide": "points: []\n",
    "« points » sans liste": "points: 3\n",
}
# Chaque valeur remplace le deuxième point d'un dessin par ailleurs correct.
BAD_POINTS = {
    "une seule valeur": "[0.05]",
    "trois valeurs": "[0.05, 0.15, 0.0]",
    "texte": "[abc, 0.15]",
    "valeur vide": "[0.05, null]",
    "point vide": "",
    "nan": "[.nan, 0.15]",
    "inf": "[0.05, .inf]",
    "virgules décimales": "[0,05, 0,15]",
}


class TestDrawNode(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        share = Path(get_package_share_directory("five_bars_description"))
        config = yaml.safe_load((share / "config" / "geometry.yaml").read_text(encoding="utf-8"))
        cls.folder = tempfile.TemporaryDirectory()
        cls.params_file = Path(cls.folder.name) / "params.yaml"
        cls.params_file.write_text(yaml.safe_dump({"/**": {"ros__parameters": {
            "geometry": config["geometry"], "limits": config["limits"]}}}), encoding="utf-8")

        rclpy.init()
        cls.node = rclpy.create_node("test_draw_node")
        cls.targets, cls.commands = [], []
        cls.sent, cls.received = [], []  # heures d'envoi et de réception (s)
        cls.node.create_subscription(PointStamped, "/five_bars/pen_target", cls.on_target, 1000)
        cls.node.create_subscription(
            Float64MultiArray, "/forward_position_controller/commands",
            lambda msg: cls.commands.append(list(msg.data)), 1000)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.folder.cleanup()

    @classmethod
    def on_target(cls, msg):
        cls.received.append(time.monotonic())
        cls.sent.append(msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec)
        cls.targets.append((msg.point.x, msg.point.y))

    # --- Outils ---------------------------------------------------------------------------

    def spin(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def write(self, text):
        """Écrit un fichier de dessin temporaire et renvoie son chemin."""
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        path = Path(folder.name) / "dessin.yaml"
        path.write_text(text, encoding="utf-8")
        return path

    def drawing(self, points, **settings):
        """Écrit un dessin ; settings ajoute des réglages (max_spacing, interval)."""
        return self.write(yaml.safe_dump({"points": [list(p) for p in points], **settings}))

    def run_node(self, drawing, spacing=None, interval=FAST, timeout=TIMEOUT,
                 wait_for=("test_draw_node",)):
        """Lance le nœud jusqu'à sa fin ; renvoie son code de retour et ce qu'il a affiché.

        spacing ou interval à None : le paramètre n'est pas donné (valeur par défaut).
        wait_for : nœuds qui doivent recevoir tous les points.
        """
        executable = os.environ["FIVE_BARS_DRAW_NODE"]
        self.assertTrue(os.path.isfile(executable), "five_bars_draw_node absent : code à écrire")
        command = [executable, "--ros-args", "--params-file", str(self.params_file),
                   "-p", f"drawing:={drawing}",
                   "-p", f"wait_for:=[{', '.join(wait_for)}]"]
        if spacing is not None:
            command += ["-p", f"max_spacing:={spacing}"]
        if interval is not None:
            command += ["-p", f"interval:={interval}"]

        self.spin(0.3)  # laisse arriver les messages du lancement précédent
        self.targets.clear()
        self.sent.clear()
        self.received.clear()
        self.commands.clear()
        with tempfile.TemporaryFile("w+", encoding="utf-8") as output:
            process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT)
            end = time.monotonic() + timeout
            try:
                while process.poll() is None:
                    self.assertLess(time.monotonic(), end, "le nœud ne s'arrête pas")
                    rclpy.spin_once(self.node, timeout_sec=0.005)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()
            self.spin(0.5)
            output.seek(0)
            return process.returncode, output.read()

    def send(self, drawing, **options):
        """Envoie un dessin valide et renvoie les points publiés."""
        code, output = self.run_node(drawing, **options)
        self.assertEqual(code, 0, output)
        return list(self.targets)

    def assert_invalid(self, drawing, reason, **options):
        code, output = self.run_node(drawing, timeout=10.0, **options)
        self.assertNotEqual(code, 0, output)
        self.assertIn("Dessin invalide", output)
        self.assertRegex(output, reason)
        self.assertEqual(self.targets, [], "des points sont partis")

    def assert_points(self, points, expected):
        self.assertEqual(len(points), len(expected), f"points publiés : {points}")
        for point, target in zip(points, expected):
            self.assertAlmostEqual(point[0], target[0], delta=READ_TOL)
            self.assertAlmostEqual(point[1], target[1], delta=READ_TOL)

    def assert_follows(self, points, vertices, spacing):
        """Les points suivent le dessin, sommet après sommet, sans écart trop grand."""
        self.assertTrue(points, "aucun point publié")
        self.assert_points(points[:1], vertices[:1])
        previous, index = points[0], 1
        for point in points[1:]:
            self.assertLess(index, len(vertices), "points publiés après la fin du dessin")
            a, b = vertices[index - 1], vertices[index]
            length = math.dist(a, b)
            cross = (b[0] - a[0]) * (point[1] - a[1]) - (b[1] - a[1]) * (point[0] - a[0])
            self.assertLessEqual(abs(cross) / length, GEOM_TOL, f"{point} hors du segment")
            self.assertLessEqual(math.dist(a, point), length + GEOM_TOL, f"{point} dépasse {b}")
            self.assertLess(math.dist(point, b), math.dist(previous, b), "le tracé n'avance pas")
            self.assertLessEqual(math.dist(previous, point), spacing + GEOM_TOL,
                                 "points trop écartés")
            if math.dist(point, b) <= READ_TOL:
                index += 1
            previous = point
        self.assertEqual(index, len(vertices), "dessin incomplet")

    def assert_interval(self, interval):
        """Chaque message est envoyé un intervalle après le précédent.

        L'heure d'envoi est écrite par le nœud dans le message : elle ne dépend pas du
        retard du test. La durée totale à la réception confirme que cette heure est vraie.
        """
        for previous, current in zip(self.sent, self.sent[1:]):
            self.assertAlmostEqual(current - previous, interval, delta=JITTER)
        self.assertAlmostEqual(self.received[-1] - self.received[0],
                               (len(self.received) - 1) * interval, delta=RECEPTION_TOL)

    # --- Fichier --------------------------------------------------------------------------

    def test_square_and_circle_are_read(self):
        for name, expected in (("carre.yaml", SQUARE), ("cercle.yaml", CIRCLE)):
            with self.subTest(drawing=name):
                self.assert_points(self.send(DRAWINGS / name, spacing=NO_SPLIT), expected)

    def test_missing_file_is_refused(self):
        self.assert_invalid("/dossier/absent.yaml", "introuvable")

    def test_syntax_error_is_reported_with_its_line(self):
        for name, text in SYNTAX_ERRORS.items():
            with self.subTest(case=name):
                self.assert_invalid(self.write(text), r"syntaxe.*ligne \d")

    def test_wrong_structure_is_refused(self):
        for name, text in BAD_STRUCTURES.items():
            with self.subTest(case=name):
                self.assert_invalid(self.write(text), "points")

    def test_badly_written_point_is_refused_with_its_number(self):
        for name, point in BAD_POINTS.items():
            with self.subTest(case=name):
                text = f"points:\n  - [0.05, 0.15]\n  - {point}\n  - [0.06, 0.15]\n"
                self.assert_invalid(self.write(text), r"point 2\b")

    # --- Découpage ------------------------------------------------------------------------

    def test_long_segments_are_split(self):
        for name, line in LINES.items():
            with self.subTest(line=name):
                self.assert_follows(self.send(self.drawing(line)), line, SPACING)

    def test_spacing_parameter_is_used(self):
        line = LINES["oblique"]
        for spacing in (0.005, 0.002, 0.020):
            with self.subTest(spacing=spacing):
                points = self.send(self.drawing(line), spacing=spacing)
                self.assert_follows(points, line, spacing)
                # Pas de découpage bien plus fin que demandé (marge pour les arrondis).
                self.assertLessEqual(len(points), math.ceil(math.dist(*line) / spacing) + 2)

    def test_short_segments_are_not_split(self):
        for name, drawing in (("segment de 8 mm", SHORT_SEGMENT), ("cercle", CIRCLE)):
            with self.subTest(drawing=name):
                self.assert_points(self.send(self.drawing(drawing)), drawing)

    def test_bad_spacing_is_refused(self):
        for spacing in (0.0, -0.010):
            with self.subTest(spacing=spacing):
                self.assert_invalid(DRAWINGS / "carre.yaml", "max_spacing", spacing=spacing)

    # --- Dessin invalide ------------------------------------------------------------------
    # Le point fautif suit un carré correct : un code qui enverrait les points avant de
    # les avoir tous vérifiés serait pris. Sans découpage, la raison vient de ce point.

    def assert_point_refused(self, point, reason):
        self.assert_invalid(self.drawing(SQUARE + [point]), reason, spacing=NO_SPLIT)

    def test_unreachable_point_is_refused(self):
        self.assert_point_refused((0.5, 0.5), "inatteignable")

    def test_point_outside_joint_limits_is_refused(self):
        self.assert_point_refused((0.018, 0.080), "hors limites")

    def test_point_causing_collision_is_refused(self):
        self.assert_point_refused((0.11, -0.080), "collision")

    def test_point_with_incoherent_inverse_model_is_refused(self):
        self.assert_point_refused((0.12, -0.060), "incohérent")

    def test_error_in_the_middle_of_a_segment_is_refused(self):
        # Les deux extrémités sont permises ; le milieu du segment est hors limites.
        self.assert_invalid(self.drawing([(0.070, 0.110), (0.110, 0.150)]), "hors limites")

    # --- Envoi ----------------------------------------------------------------------------

    def test_valid_drawing_is_sent_at_regular_interval(self):
        control = subprocess.Popen([os.environ["FIVE_BARS_CONTROL_NODE"], "--ros-args",
                                    "--params-file", str(self.params_file)])
        self.addCleanup(control.wait, 10)
        self.addCleanup(control.terminate)
        end = time.monotonic() + 10.0
        while (self.node.count_publishers("/forward_position_controller/commands") != 1
               or self.node.count_subscribers("/five_bars/pen_target") != 2):
            self.assertLess(time.monotonic(), end, "le nœud de contrôle n'a pas démarré")
            self.spin(0.1)

        for name, option, interval in (("par défaut", None, 1.0), ("0,2 s", 0.2, 0.2)):
            with self.subTest(interval=name):
                points = self.send(DRAWINGS / "carre.yaml", interval=option,
                                   wait_for=("test_draw_node", "five_bars_control"))
                self.assert_follows(points, SQUARE, SPACING)
                self.assertEqual(len(self.commands), len(points),
                                 "le nœud de contrôle a refusé des points")
                self.assert_interval(interval)

    def test_bad_interval_is_refused(self):
        for interval in (0.0, -1.0):
            with self.subTest(interval=interval):
                self.assert_invalid(DRAWINGS / "carre.yaml", "interval", interval=interval)

    # --- Réglages écrits dans le fichier du dessin ----------------------------------------

    def test_settings_from_the_file_are_applied(self):
        line = LINES["oblique"]
        path = self.drawing(line, max_spacing=0.005, interval=0.2)
        points = self.send(path, interval=None)  # aucun réglage en ligne de commande
        self.assert_follows(points, line, 0.005)
        self.assert_interval(0.2)

    def test_command_line_overrides_the_file(self):
        line = LINES["oblique"]
        path = self.drawing(line, max_spacing=0.005, interval=0.2)
        points = self.send(path, spacing=0.020, interval=0.1)
        self.assert_follows(points, line, 0.020)
        # Avec les 5 mm du fichier, il y aurait au moins 11 points.
        self.assertLessEqual(len(points), 5)
        self.assert_interval(0.1)

    def test_bad_setting_in_the_file_is_refused(self):
        for name, value in (("max_spacing", "abc"), ("max_spacing", 0.0),
                            ("interval", "abc"), ("interval", -1.0)):
            with self.subTest(setting=name, value=value):
                path = self.drawing(LINES["oblique"], **{name: value})
                self.assert_invalid(path, name, interval=None)


if __name__ == "__main__":
    unittest.main(verbosity=2)
