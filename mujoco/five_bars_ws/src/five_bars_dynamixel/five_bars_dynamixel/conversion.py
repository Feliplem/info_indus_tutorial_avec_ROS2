"""Conversion entre les angles du modèle et les positions des moteurs Dynamixel AX-12A.

* Modèle : q1 et q4 en radians, angles absolus des bras par rapport à l'axe x0.
* Moteur : position entière de 0 à 1023, qui couvre 300° (documentation ROBOTIS de l'AX-12A).

La calibration de chaque moteur est à mesurer sur le robot :
  * zero_position : position du moteur quand le bras est aligné sur x0 (angle nul) ;
  * direction : +1 si l'angle du bras augmente avec la position du moteur, -1 sinon.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

POSITION_MIN = 0
POSITION_MAX = 1023
RANGE = math.radians(300.0)        # course couverte par les positions 0 à 1023
STEP = RANGE / POSITION_MAX         # un pas de position, en radians (environ 0,29°)


@dataclass(frozen=True)
class Calibration:
    zero_position: float  # position du moteur pour un angle nul (peut sortir de 0..1023)
    direction: int        # +1 ou -1


def angle_to_position(q: float, calibration: Calibration) -> int:
    """Angle du modèle (rad) -> position à envoyer au moteur (0 à 1023).

    Lève ValueError si la position sort de la course du moteur.
    """
    position = round(calibration.zero_position + calibration.direction * q / STEP)
    if not POSITION_MIN <= position <= POSITION_MAX:
        raise ValueError(f"angle {math.degrees(q):.1f}° hors de la course du moteur (position {position})")
    return position


def position_to_angle(position: int, calibration: Calibration) -> float:
    """Position lue sur le moteur (0 à 1023) -> angle du modèle (rad)."""
    if not POSITION_MIN <= position <= POSITION_MAX:
        raise ValueError(f"position {position} hors de 0..{POSITION_MAX}")
    return calibration.direction * (position - calibration.zero_position) * STEP
