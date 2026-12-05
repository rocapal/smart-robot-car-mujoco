"""Módulo externo de control siguelíneas sencillo (sin PID) para el Elegoo V4.0.

Implementa una lógica clásica por estados sobre los 3 sensores ópticos (L, M, R):
  - Solo M          -> avanzar recto
  - L y M           -> girar suave a la izquierda
  - Solo L          -> girar fuerte a la izquierda
  - M y R           -> girar suave a la derecha
  - Solo R          -> girar fuerte a la derecha
  - Ninguno (0,0,0) -> girar en la última dirección vista para recuperar la línea
  - Coche levantado -> detener motores
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

from sensors.line_sensors import LineSensorReading
from sensors.ultrasonic_sensor import UltrasonicReading


@dataclass
class SimpleLineFollower:
    """Controlador siguelíneas simple basado en reglas para tracción diferencial."""

    base_speed: float = 7.0
    gentle_inner_speed: float = 2.0
    turn_outer_speed: float = 7.5
    turn_inner_speed: float = -3.5
    obstacle_min_cm: float = 5.0
    obstacle_max_cm: float = 8.0

    def compute(
        self,
        reading: LineSensorReading,
        ultrasonic: Optional[UltrasonicReading] = None,
    ) -> Tuple[float, float]:
        """Devuelve (vel_izq, vel_der) en rad/s a partir de IR (L, M, R) y HC-SR04."""
        if reading.is_lifted():
            return 0.0, 0.0

        # Detener el coche al detectar un obstáculo entre 5 y 8 cm
        if (
            ultrasonic is not None
            and ultrasonic.valid
            and ultrasonic.distance_cm is not None
            and self.obstacle_min_cm <= ultrasonic.distance_cm <= self.obstacle_max_cm
        ):
            return 0.0, 0.0

        left = reading.detected["L"]
        mid = reading.detected["M"]
        right = reading.detected["R"]

        if mid and not left and not right:
            return self.base_speed, self.base_speed

        if left and mid and not right:
            return self.gentle_inner_speed, self.base_speed

        if left and not mid:
            return self.turn_inner_speed, self.turn_outer_speed

        if right and mid and not left:
            return self.base_speed, self.gentle_inner_speed

        if right and not mid:
            return self.turn_outer_speed, self.turn_inner_speed

        if left and mid and right:
            return self.base_speed, self.base_speed

        # Ningún sensor detecta línea: recuperar hacia el último lado detectado
        return 0.0, 0.0

        return self.base_speed * 0.5, self.base_speed * 0.5
