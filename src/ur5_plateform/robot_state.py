"""État du robot partagé entre threads, sous forme d'instantané immuable.

Le thread de réception RTDE remplace l'instantané à chaque nouveau paquet ;
les autres threads le lisent quand ils en ont besoin. Remplacer un attribut
est atomique en CPython et l'objet ne change jamais, donc un lecteur ne voit
jamais un état à moitié écrit, sans verrou.
"""

from collections.abc import Iterable
from dataclasses import dataclass
from typing import Self
import time

ZERO6 = (0.0,) * 6


@dataclass(frozen=True)
class RobotState:
    timestamp: float  # time.monotonic() à la réception, pour détecter un état périmé
    pose: tuple  # TCP dans la base : x, y, z [m], rotvec [rad]
    joints: tuple  # [rad]
    speed: tuple  # vitesse TCP : linéaire [m/s], angulaire [rad/s]

    @classmethod
    def now(
        cls, pose: Iterable[float], joints: Iterable[float], speed: Iterable[float]
    ) -> Self:
        return cls(time.monotonic(), tuple(pose), tuple(joints), tuple(speed))

    def age_s(self, now: float | None = None) -> float:
        return (time.monotonic() if now is None else now) - self.timestamp


# Affiché tant qu'aucune donnée n'est arrivée (comme les zéros d'avant)
IDLE_STATE = RobotState(0.0, ZERO6, ZERO6, ZERO6)
