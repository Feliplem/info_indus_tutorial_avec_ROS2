"""Graphe d'un dessin enregistré : points demandés, tracé du stylo, écarts et effet du jeu.

    python3 plot.py [fichier.csv] [--jeu 1.0] [--grossissement 10] [--sortie graphe.png]

Sans fichier, prend le dernier tracé enregistré. Ne nécessite pas ROS.
Les écarts sont trop petits pour être visibles : ils sont grossis (traits rouges).
Le tracé et les zones de jeu sont à l'échelle réelle.
"""
import argparse
import math
import statistics
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import yaml
from matplotlib.collections import LineCollection, PolyCollection
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.widgets import Slider

SRC = Path(__file__).resolve().parents[2]
sys.path += [str(SRC / "five_bars_trace"), str(SRC / "five_bars_kinematics")]

from five_bars_kinematics import Geometry  # noqa: E402
from five_bars_trace.trace import (  # noqa: E402
    ESTIMATED, REQUESTED, SIMULATED, arrival_positions, path_errors, pen_zone, read_trace)

# ------------------------------------------------------------------ valeurs à modifier
JEU_DEG = 0.0         # jeu de chaque bras, de part et d'autre (degrés) : À MESURER sur le robot
CRITERE_MM = 0.5      # écart maximal accepté à chaque point (mm)
PAS_MOTEUR_DEG = 300 / 1023  # un pas d'AX-12A : le moteur s'arrête à un demi-pas près
# --------------------------------------------------------------------------------------

JEU_MAX_DEG = 3.0     # fin du curseur
GROSSISSEMENTS = (1, 2, 5, 10, 20, 50, 100)
NOMS = {SIMULATED: "simulé", ESTIMATED: "estimé par les angles"}
GRIS, GRIS_CLAIR, BLEU, ORANGE, ROUGE = "#666666", "#d9d9d9", "#257de0", "#f47230", "#ec4647"


def load_geometry():
    path = SRC / "five_bars_description" / "config" / "geometry.yaml"
    g = yaml.safe_load(path.read_text(encoding="utf-8"))["geometry"]
    return Geometry(g["l0"], g["l1"], g["l2"], g["l3"], g["l4"], g["pen_dx"], g["pen_dy"])


def latest_trace():
    files = sorted((SRC / "five_bars_trace" / "traces").glob("*.csv"),
                   key=lambda path: path.stat().st_mtime)
    if not files:
        sys.exit("Aucun tracé enregistré : donner le chemin d'un fichier CSV")
    return files[-1]


class Analysis:
    """Écart et effet du jeu, pour chaque point demandé (en mm)."""

    def __init__(self, path, geometry):
        self.path, self.geometry = Path(path), geometry
        trace = read_trace(path)
        self.targets = trace[REQUESTED]
        self.kind = SIMULATED if trace[SIMULATED] else ESTIMATED
        samples = trace[self.kind]
        if not self.targets or not samples:
            raise ValueError("il faut des points demandés et des positions du stylo")

        times = [t for t, _, _ in self.targets]
        gaps = [b - a for a, b in zip(times, times[1:])]
        interval = statistics.median(gaps) if gaps else 1.0
        self.points = [(1000 * x, 1000 * y) for _, x, y in self.targets]
        self.arrivals = [(1000 * x, 1000 * y)
                         for _, x, y in arrival_positions(self.targets, samples, interval)]
        self.errors = [math.dist(p, a) for p, a in zip(self.points, self.arrivals)]
        self.path_error = 1000 * max(path_errors(self.targets, samples), default=0.0)

        # Avant l'envoi du 2e point, le stylo rejoint le départ : ce n'est pas le dessin.
        start = times[1] if gaps else times[0]
        self.approach = [(1000 * x, 1000 * y) for t, x, y in samples if t < start]
        self.line = self.approach[-1:] + [
            (1000 * x, 1000 * y) for t, x, y in samples if t >= start]

    def zones(self, play_deg):
        """Zone possible du stylo autour de chaque point, avec ce jeu et un demi-pas moteur."""
        angle = math.radians(play_deg + PAS_MOTEUR_DEG / 2)
        return [[(1000 * u, 1000 * v) for u, v in pen_zone(x, y, angle, self.geometry)]
                for _, x, y in self.targets]

    def tolerances(self, play_deg):
        return [max(math.dist(point, corner) for corner in zone)
                for point, zone in zip(self.points, self.zones(play_deg))]


def print_table(data, play_deg):
    print(f"{data.path.name} : tracé {NOMS[data.kind]}, jeu de ±{play_deg:g}° par bras")
    print("point     x (mm)   y (mm)   écart (mm)   tolérance (mm)   pire cas (mm)")
    rows = zip(data.points, data.errors, data.tolerances(play_deg))
    for number, ((x, y), error, tolerance) in enumerate(rows, start=1):
        mark = "   <-- hors critère" if error > CRITERE_MM else ""
        print(f"{number:5d} {x:10.1f} {y:8.1f} {error:12.3f} {tolerance:16.3f} "
              f"{error + tolerance:15.3f}{mark}")


def default_zoom(data):
    """Plus fort grossissement pour lequel les traits d'écart restent lisibles."""
    largest = max(data.errors)
    width = max(max(axis) - min(axis) for axis in zip(*data.points)) or 10.0
    return max((z for z in GROSSISSEMENTS if z * largest <= width / 8), default=1)


def magnify(origin, point, zoom):
    return tuple(o + zoom * (p - o) for o, p in zip(origin, point))


def draw(data, play_deg, zoom, interactive):
    fig, ax = plt.subplots(figsize=(8, 8.6))
    fig.subplots_adjust(left=0.1, right=0.97, top=0.87, bottom=0.25 if interactive else 0.16)

    ax.plot(*zip(*data.approach), color=GRIS_CLAIR, lw=1.5, ls=":", zorder=1)
    ax.plot(*zip(*data.points), color=GRIS, lw=1.5, ls=(0, (6, 4)), zorder=3)
    ax.plot(*zip(*data.line), color=BLEU, lw=2, zorder=2)
    zones = ax.add_collection(PolyCollection([], facecolor=ORANGE, alpha=0.22, zorder=1.5))
    arrows = ax.add_collection(LineCollection([], colors=ROUGE, linewidths=2, zorder=6))
    bad = [error > CRITERE_MM for error in data.errors]
    ax.scatter(*zip(*data.points), s=36, zorder=5, edgecolors="white", linewidths=1.2,
               c=[ROUGE if b else GRIS for b in bad], marker="o")
    title = ax.set_title("", loc="left", fontsize=10, color=GRIS)
    fig.suptitle(f"Dessin demandé et tracé {NOMS[data.kind]} du stylo", x=0.1, ha="left",
                 fontsize=14)

    def update(play, factor):
        zones.set_verts(data.zones(play))
        arrows.set_segments([(point, magnify(point, arrival, factor))
                             for point, arrival in zip(data.points, data.arrivals)])
        worst = max(range(len(data.errors)), key=data.errors.__getitem__)
        cases = [e + t for e, t in zip(data.errors, data.tolerances(play))]
        verdict = (f"{sum(bad)} point(s) au-dessus de {CRITERE_MM:g} mm" if any(bad)
                   else f"critère de {CRITERE_MM:g} mm respecté")
        title.set_text(
            f"Écart maximal aux points : {data.errors[worst]:.2f} mm (point {worst + 1}), {verdict}\n"
            f"Écart maximal entre les points : {data.path_error:.2f} mm\n"
            f"Pire cas avec un jeu de ±{play:.2f}° par bras : {max(cases):.2f} mm")
        ax.legend(
            handles=[
                Line2D([], [], color=GRIS, lw=1.5, ls=(0, (6, 4)), marker="o", label="demandé"),
                Line2D([], [], color=BLEU, lw=2, label=f"tracé {NOMS[data.kind]}"),
                Line2D([], [], color=ROUGE, lw=2, label=f"écart au point (× {factor:g})"),
                Patch(facecolor=ORANGE, alpha=0.22, label="jeu et demi-pas moteur"),
                Line2D([], [], color=GRIS_CLAIR, lw=1.5, ls=":", label="trajet jusqu'au départ"),
            ],
            loc="upper center", bbox_to_anchor=(0.5, -0.09), ncol=3, frameon=False, fontsize=9)
        fig.canvas.draw_idle()

    xs, ys = zip(*(data.points + data.line))
    margin = 0.18 * max(max(xs) - min(xs), max(ys) - min(ys), 10.0)
    ax.set_xlim(min(xs) - margin, max(xs) + margin)
    ax.set_ylim(min(ys) - margin, max(ys) + margin)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.grid(color="#ececec", lw=1)
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
    update(play_deg, zoom)

    if interactive:
        play_slider = Slider(fig.add_axes([0.32, 0.07, 0.5, 0.025]), "Jeu par bras (± degrés) ",
                             0.0, max(JEU_MAX_DEG, play_deg), valinit=play_deg, valstep=0.05,
                             color=ORANGE)
        zoom_slider = Slider(fig.add_axes([0.32, 0.03, 0.5, 0.025]), "Grossissement des écarts ",
                             1, max(100, zoom), valinit=zoom, valstep=1, color=ROUGE)
        for slider in (play_slider, zoom_slider):
            slider.on_changed(lambda _: update(play_slider.val, zoom_slider.val))
        fig.sliders = (play_slider, zoom_slider)  # sinon Python les supprime
    return fig


def main():
    parser = argparse.ArgumentParser(description="Graphe d'un dessin enregistré")
    parser.add_argument("fichier", nargs="?", help="fichier CSV (par défaut : le dernier)")
    parser.add_argument("--jeu", type=float, default=JEU_DEG,
                        help="jeu de chaque bras, de part et d'autre (degrés)")
    parser.add_argument("--grossissement", type=float, help="des écarts (par défaut : auto)")
    parser.add_argument("--sortie", help="enregistre une image au lieu d'ouvrir une fenêtre")
    args = parser.parse_args()
    if args.jeu < 0:
        parser.error("le jeu doit être positif ou nul")

    try:
        data = Analysis(args.fichier or latest_trace(), load_geometry())
        print_table(data, args.jeu)
        zoom = args.grossissement or default_zoom(data)
        fig = draw(data, args.jeu, zoom, interactive=args.sortie is None)
    except (OSError, ValueError) as error:
        sys.exit(f"Erreur : {error}")
    if args.sortie:
        fig.savefig(args.sortie, dpi=150)
        print(f"Image enregistrée : {args.sortie}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
