"""Écart entre le dessin demandé et le tracé du stylo (sans dépendance ROS).

Une position est un triplet (t, x, y) : temps en secondes, x et y en mètres (repère R0).
- targets : points demandés ; t est l'heure d'envoi du point ;
- samples : positions successives du stylo ; t est l'heure de la mesure.

Les deux listes sont dans l'ordre du temps et utilisent la même horloge.
"""
import csv
import math

from five_bars_kinematics import forward_kinematics, inverse_kinematics

# Origine d'une position, dans le fichier CSV
REQUESTED = "demande"   # point envoyé par le nœud de dessin
ESTIMATED = "estime"    # stylo calculé à partir des angles des moteurs (simulation et robot réel)
SIMULATED = "simule"    # stylo lu dans MuJoCo (simulation seulement)
KINDS = (REQUESTED, ESTIMATED, SIMULATED)
HEADER = ["origine", "t", "x", "y"]


def arrival_errors(targets, samples, interval):
    """Distance (m) entre chaque point demandé et le stylo, juste avant l'envoi du point suivant.

    Le dernier point est évalué un intervalle après son envoi.
    ValueError si le stylo n'a pas été mesuré entre l'envoi d'un point et celui du suivant.
    """
    return [math.dist(target[1:], position[1:])
            for target, position in zip(targets, arrival_positions(targets, samples, interval))]


def arrival_positions(targets, samples, interval):
    """Dernière position du stylo avant l'envoi du point suivant, pour chaque point demandé."""
    ends = [t for t, _, _ in targets[1:]] + [t + interval for t, _, _ in targets[-1:]]
    positions = []
    for number, ((start, _, _), end) in enumerate(zip(targets, ends), start=1):
        window = [sample for sample in samples if start <= sample[0] < end]
        if not window:
            raise ValueError(f"stylo non mesuré pour le point {number}")
        positions.append(window[-1])
    return positions


def path_errors(targets, samples):
    """Distance (m) entre chaque position du stylo et le segment qu'il doit suivre.

    Le trajet jusqu'au premier point n'est pas compté.
    """
    errors = []
    index = 0  # dernier point envoyé
    for t, x, y in samples:
        while index + 1 < len(targets) and t >= targets[index + 1][0]:
            index += 1
        if index > 0:
            errors.append(
                _distance_to_segment((x, y), targets[index - 1][1:], targets[index][1:]))
    return errors


def _distance_to_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    # Position du point le plus proche : 0 au début du segment, 1 à la fin.
    ratio = 0.0
    if length2 > 0.0:
        ratio = min(1.0, max(0.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    return math.dist(p, (a[0] + ratio * dx, a[1] + ratio * dy))


def pen_zone(x, y, angle_error, geometry):
    """Contour de la zone où peut être le stylo si chaque bras se décale de ± angle_error (rad).

    Le MGI donne les angles du point (x, y). Le MGD donne ensuite la position du stylo pour
    les quatre cas extrêmes : la zone dépend donc de la position du point.
    ValueError si le point est inatteignable.
    """
    angles = inverse_kinematics(x, y, geometry)
    if angles is None:
        raise ValueError(f"point inatteignable : ({1000 * x:.1f} ; {1000 * y:.1f}) mm")
    q1, q4 = angles
    corners = [forward_kinematics(q1 + i * angle_error, q4 + j * angle_error, geometry)
               for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    if None in corners:
        raise ValueError("jeu trop grand : la chaîne ne peut plus se fermer")
    return corners


def pen_tolerance(x, y, angle_error, geometry):
    """Plus grand déplacement du stylo (m) si chaque bras se décale de ± angle_error (rad).

    ValueError si le point (x, y) est inatteignable.
    """
    return max(math.dist((x, y), corner) for corner in pen_zone(x, y, angle_error, geometry))


def write_trace(path, trace):
    """Écrit {origine: [(t, x, y), ...]} dans un fichier CSV."""
    with open(path, "w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(HEADER)
        for kind in KINDS:
            writer.writerows([kind, *position] for position in trace.get(kind, []))


def read_trace(path):
    """Relit un fichier de write_trace ; une origine absente du fichier donne une liste vide.

    ValueError si le fichier n'est pas un tracé valide.
    """
    trace = {kind: [] for kind in KINDS}
    with open(path, newline="", encoding="utf-8") as file:
        rows = csv.reader(file)
        if next(rows, None) != HEADER:
            raise ValueError("ce fichier n'est pas un tracé : en-tête incorrect")
        for row in rows:
            if len(row) != len(HEADER) or row[0] not in trace:
                raise ValueError(f"ligne {rows.line_num} incorrecte : {row}")
            trace[row[0]].append(tuple(float(value) for value in row[1:]))
    return trace
