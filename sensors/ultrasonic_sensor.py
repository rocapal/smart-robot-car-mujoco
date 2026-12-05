"""Modelo físico realista del sensor ultrasónico HC-SR04 (40 kHz) para MuJoCo.

Características físicas modeladas:
  - Geometría bistática real con transmisor T (ultrasonic_tx) y receptor R (ultrasonic_rx)
    separados 26 mm: los rayos se emiten desde T y el tiempo de vuelo es (d_TX + d_RX) / 2.
  - Cono multi-rayo de 2 anillos (15 rayos totales a 25 Hz -> < 0.02 ms/paso):
      * 1 rayo central (0°, ganancia 1.0)
      * 6 rayos en anillo efectivo de 15° (±7.5°, ganancia 0.85)
      * 8 rayos en anillo secundario de 30° (±15°, ganancia 0.25)
  - Filtro de ángulo de incidencia especular (~23° pared lisa, ~28.5° cartón corrugado)
    y energía de eco E = g * R * cos(theta)^k / d^2 leída de geom.user = [R, k].
  - Minimum pooling (primer eco válido), zona muerta (<2 cm), timeout (>4.0 m),
    ruido gaussiano dependiente de SNR y cuantización de pulseIn() (4 us).
  - Visualización sin sombras (mjGEOM_LINE + mjCAT_DECOR):
      * Azul: rayos emitidos desde T
      * Rojo: rebotes/ecos válidos que regresan a R
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Tuple

import mujoco
import numpy as np


SPEED_OF_SOUND_M_S = 343.0
DEFAULT_ACOUSTIC_R = 0.85
DEFAULT_ACOUSTIC_K = 4.5


@dataclass
class UltrasonicReading:
    """Lectura completa del sensor HC-SR04 en un instante."""

    distance_m: Optional[float]
    distance_cm: Optional[float]
    echo_us: int
    valid: bool
    hit_geom_name: Optional[str]
    tx_origin: np.ndarray
    rx_origin: np.ndarray
    hit_point: Optional[np.ndarray]
    emitted_endpoints: List[np.ndarray]
    bounce_points: List[np.ndarray]
    echo_energy: float
    incidence_deg: Optional[float]

    def format_status(self) -> str:
        """Devuelve una cadena compacta para consola."""
        if not self.valid or self.distance_cm is None:
            return "US=  --- cm (timeout)"
        target = f" [{self.hit_geom_name}]" if self.hit_geom_name else ""
        return f"US={self.distance_cm:5.1f} cm ({self.echo_us:5d} us){target}"


def _build_two_ring_cone() -> Tuple[np.ndarray, np.ndarray]:
    """Genera 15 direcciones unitarias locales (+X) y sus ganancias de lóbulo."""
    rays = [[1.0, 0.0, 0.0]]
    gains = [1.0]

    # Anillo efectivo 15° (±7.5°): 6 rayos con ganancia alta
    a_eff = np.deg2rad(7.5)
    for k in range(6):
        phi = k * (2.0 * np.pi / 6.0)
        rays.append([np.cos(a_eff), np.sin(a_eff) * np.cos(phi), np.sin(a_eff) * np.sin(phi)])
        gains.append(0.85)

    # Anillo secundario 30° (±15°): 8 rayos con ganancia reducida (lóbulos externos)
    a_ext = np.deg2rad(15.0)
    for k in range(8):
        phi = k * (2.0 * np.pi / 8.0)
        rays.append([np.cos(a_ext), np.sin(a_ext) * np.cos(phi), np.sin(a_ext) * np.sin(phi)])
        gains.append(0.25)

    arr = np.asarray(rays, dtype=np.float64)
    arr /= np.linalg.norm(arr, axis=1, keepdims=True)
    return arr, np.asarray(gains, dtype=np.float64)


class HCSR04Sensor:
    """Simulador físico bistático del sensor ultrasónico HC-SR04 sobre MuJoCo."""

    def __init__(
        self,
        model: mujoco.MjModel,
        tx_site: str = "ultrasonic_tx",
        rx_site: str = "ultrasonic_rx",
        min_range_m: float = 0.02,
        max_range_m: float = 4.0,
        echo_threshold: float = 0.065,
        base_noise_m: float = 0.0025,
        sample_period_s: float = 0.04,
        vis_max_range_m: float = 1.2,
        seed: Optional[int] = 104,
    ) -> None:
        self.model = model
        self.min_range_m = min_range_m
        self.max_range_m = max_range_m
        self.echo_threshold = echo_threshold
        self.base_noise_m = base_noise_m
        self.sample_period_s = sample_period_s
        self.vis_max_range_m = vis_max_range_m
        self.rng = np.random.default_rng(seed)

        self.tx_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, tx_site)
        self.rx_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, rx_site)
        if self.tx_site_id < 0 or self.rx_site_id < 0:
            raise ValueError(f"No se encontraron los sites '{tx_site}' y/o '{rx_site}' en el modelo.")

        self.car_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "car_chassis")

        # Intersectar geometría física del entorno (grupo 0: suelo, paredes, obstáculos)
        self._geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self._geomid_out = np.zeros(1, dtype=np.int32)
        self._normal_out = np.zeros(3, dtype=np.float64)

        self._local_rays, self._ray_gains = _build_two_ring_cone()
        self._last_sample_time: float = -1e9
        self._cached_reading: Optional[UltrasonicReading] = None

    def _get_acoustic_params(self, geom_id: int) -> Tuple[float, float]:
        """Lee (R_acustica, k_especular) desde geom_user del modelo MJCF."""
        if self.model.nuser_geom >= 2 and 0 <= geom_id < self.model.ngeom:
            r_val = float(self.model.geom_user[geom_id, 0])
            k_val = float(self.model.geom_user[geom_id, 1])
            if r_val > 0.0 and k_val > 0.0:
                return r_val, k_val
        return DEFAULT_ACOUSTIC_R, DEFAULT_ACOUSTIC_K

    def read(self, data: mujoco.MjData, force: bool = False) -> UltrasonicReading:
        """Devuelve la lectura del HC-SR04 respetando el periodo de muestreo (~25 Hz)."""
        sim_t = float(data.time)
        if sim_t < self._last_sample_time:
            self._last_sample_time = -1e9
            self._cached_reading = None

        if (
            not force
            and self._cached_reading is not None
            and (sim_t - self._last_sample_time) < self.sample_period_s
        ):
            return self._cached_reading

        tx_pos = data.site_xpos[self.tx_site_id].copy()
        rx_pos = data.site_xpos[self.rx_site_id].copy()
        xmat = data.site_xmat[self.tx_site_id].reshape(3, 3)

        best_dist = float("inf")
        best_hit: Optional[np.ndarray] = None
        best_geom_id = -1
        best_energy = 0.0
        best_r = DEFAULT_ACOUSTIC_R
        best_cos = 1.0

        emitted_endpoints: List[np.ndarray] = []
        bounce_points: List[np.ndarray] = []

        for local_dir, lobe_gain in zip(self._local_rays, self._ray_gains):
            world_dir = xmat @ local_dir
            # flg_static=True incluye tanto geometría estática (pared) como dinámica (caja)
            dist_tx = float(
                mujoco.mj_ray(
                    self.model,
                    data,
                    tx_pos,
                    world_dir,
                    self._geomgroup,
                    True,
                    self.car_body_id,
                    self._geomid_out,
                    self._normal_out,
                )
            )
            hit_gid = int(self._geomid_out[0])

            # Punto final visual del rayo emitido (azul)
            if dist_tx > 0.0:
                vis_d = min(dist_tx, self.vis_max_range_m)
                emitted_endpoints.append(tx_pos + vis_d * world_dir)
            else:
                emitted_endpoints.append(tx_pos + self.vis_max_range_m * world_dir)

            if dist_tx <= 0.0 or dist_tx > self.max_range_m or hit_gid < 0:
                continue

            cos_theta = float(-np.dot(world_dir, self._normal_out))
            if cos_theta <= 0.0:
                continue

            r_ac, k_spec = self._get_acoustic_params(hit_gid)

            # Filtro de reflexión especular (~23° pared lisa k=6.0, ~28.5° cartón k=3.8)
            max_angle_deg = max(20.0, 38.0 - 2.5 * k_spec)
            if cos_theta < np.cos(np.deg2rad(max_angle_deg)):
                continue

            hit_pt = tx_pos + dist_tx * world_dir
            dist_rx = float(np.linalg.norm(hit_pt - rx_pos))
            dist_tof = 0.5 * (dist_tx + dist_rx)
            if dist_tof > self.max_range_m:
                continue

            # Energía de eco recibida: E = g_lobulo * R * cos(theta)^k / d^2
            d_eff = max(dist_tof, 0.04)
            energy = float(lobe_gain) * r_ac * (cos_theta ** k_spec) / (d_eff * d_eff)
            if energy < self.echo_threshold:
                continue

            # Eco válido: regresa hacia el receptor R
            bounce_points.append(hit_pt)

            # Minimum pooling (primer frente de onda recibido)
            if dist_tof < best_dist:
                best_dist = dist_tof
                best_hit = hit_pt
                best_geom_id = hit_gid
                best_energy = energy
                best_r = r_ac
                best_cos = cos_theta

        if best_hit is None:
            reading = UltrasonicReading(
                distance_m=None,
                distance_cm=None,
                echo_us=0,
                valid=False,
                hit_geom_name=None,
                tx_origin=tx_pos,
                rx_origin=rx_pos,
                hit_point=None,
                emitted_endpoints=emitted_endpoints,
                bounce_points=bounce_points,
                echo_energy=0.0,
                incidence_deg=None,
            )
        else:
            if best_dist < self.min_range_m:
                noisy_dist = self.min_range_m
            else:
                sigma = self.base_noise_m * (1.0 + 0.15 * best_dist) / np.sqrt(max(best_r * (best_cos ** 2), 0.12))
                noisy_dist = float(np.clip(best_dist + self.rng.normal(0.0, sigma), self.min_range_m, self.max_range_m))

            # Cuantización de pulseIn() en Arduino Uno (4 us)
            raw_us = (2.0 * noisy_dist / SPEED_OF_SOUND_M_S) * 1e6
            echo_us = int(round(raw_us / 4.0) * 4)
            quant_dist_m = (echo_us * 1e-6 * SPEED_OF_SOUND_M_S) * 0.5

            geom_name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, best_geom_id)
            reading = UltrasonicReading(
                distance_m=quant_dist_m,
                distance_cm=quant_dist_m * 100.0,
                echo_us=echo_us,
                valid=True,
                hit_geom_name=geom_name,
                tx_origin=tx_pos,
                rx_origin=rx_pos,
                hit_point=best_hit,
                emitted_endpoints=emitted_endpoints,
                bounce_points=bounce_points,
                echo_energy=best_energy,
                incidence_deg=float(np.rad2deg(np.arccos(np.clip(best_cos, -1.0, 1.0)))),
            )

        self._last_sample_time = sim_t
        self._cached_reading = reading
        return reading


def _add_decor_line(
    scn: "mujoco.MjvScene",
    p0: np.ndarray,
    p1: np.ndarray,
    rgba: np.ndarray,
    width_px: float = 1.8,
) -> None:
    """Añade una línea decorativa (mjGEOM_LINE + mjCAT_DECOR) que no proyecta sombras."""
    if scn.ngeom >= scn.maxgeom:
        return
    geom = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(
        geom,
        mujoco.mjtGeom.mjGEOM_LINE,
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.eye(3, dtype=np.float64).ravel(),
        rgba,
    )
    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_LINE, width_px, p0, p1)
    geom.category = mujoco.mjtCatBit.mjCAT_DECOR
    scn.ngeom += 1


def draw_ultrasonic_rays(
    viewer: "mujoco.viewer.Handle",
    reading: UltrasonicReading,
    show_emitted: bool = True,
    show_bounces: bool = True,
    reset_scene: bool = False,
) -> None:
    """Dibuja los rayos emitidos (azul desde T) y rebotes válidos (rojo hacia R) sin sombras."""
    scn = viewer.user_scn
    if reset_scene:
        scn.ngeom = 0

    if show_emitted:
        blue_rgba = np.array([0.12, 0.52, 1.0, 0.72], dtype=np.float32)
        for end_pt in reading.emitted_endpoints:
            _add_decor_line(scn, reading.tx_origin, end_pt, blue_rgba, width_px=1.6)

    if show_bounces:
        red_rgba = np.array([1.0, 0.14, 0.14, 0.90], dtype=np.float32)
        for hit_pt in reading.bounce_points:
            _add_decor_line(scn, hit_pt, reading.rx_origin, red_rgba, width_px=2.2)

        if reading.valid and reading.hit_point is not None and scn.ngeom < scn.maxgeom:
            geom = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_SPHERE,
                np.array([0.006, 0.0, 0.0], dtype=np.float64),
                reading.hit_point,
                np.eye(3, dtype=np.float64).ravel(),
                np.array([1.0, 0.10, 0.10, 0.95], dtype=np.float32),
            )
            geom.category = mujoco.mjtCatBit.mjCAT_DECOR
            scn.ngeom += 1
