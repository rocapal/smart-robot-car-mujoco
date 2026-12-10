"""Modelo físico de los 3 sensores ópticos IR reflexivos (L, M, R) del Elegoo V4.0.

Simula los fototransistores ITR20001 del módulo LTI-PCB-V1.0 mediante raycasting
en cono (mujoco.mj_ray) sobre la textura real del suelo (circuit_floor.png),
incluyendo:
  - Cono de 9 rayos (~3 mm de huella a 8 mm de altura) para transiciones analógicas suaves.
  - Curva física de respuesta frente a distancia (pico en ~7.5 mm, caída al levantar el coche).
  - Ley del coseno de Lambert según ángulo de incidencia.
  - Misma escala y polaridad que analogRead() en el Elegoo V4.0 (0..1023):
      * Suelo / alta reflexión IR -> valor bajo (~150..300)
      * Cinta negra / baja reflexión -> valor alto (~800..920)
      * Coche levantado / sin rebote -> saturación alta (~990..1023)
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Optional, Tuple

import mujoco
import numpy as np
from PIL import Image


ROOT_DIR = Path(__file__).resolve().parent.parent
DEFAULT_FLOOR_TEX = ROOT_DIR / "assets" / "scene" / "textures" / "circuit_floor.png"
SENSOR_NAMES = ("L", "M", "R")


@dataclass
class LineSensorReading:
    """Lectura completa de los 3 sensores ópticos L, M, R en un instante."""

    adc: Dict[str, int]
    detected: Dict[str, bool]
    reflection: Dict[str, float]
    distance_m: Dict[str, float]
    origins: Dict[str, np.ndarray]
    hit_points: Dict[str, Optional[np.ndarray]]

    def is_lifted(self, air_threshold: int = 950) -> bool:
        """Indica si los 3 sensores están en el aire (sin rebote IR), igual que el firmware Elegoo."""
        return all(self.adc[k] >= air_threshold for k in SENSOR_NAMES)

    def format_status(self) -> str:
        """Devuelve una cadena compacta para monitorización en consola."""
        bits = "".join("■" if self.detected[k] else "□" for k in SENSOR_NAMES)
        air_tag = " [AIRE]" if self.is_lifted() else ""
        return (
            f"L={self.adc['L']:4d}  M={self.adc['M']:4d}  R={self.adc['R']:4d}  "
            f"[{bits}]  d_M={self.distance_m['M']*1000:4.1f}mm{air_tag}"
        )


def _build_cone_rays() -> Tuple[np.ndarray, np.ndarray]:
    """Genera 9 direcciones unitarias locales (eje -Z) y sus pesos gaussianos."""
    rays = [[0.0, 0.0, -1.0]]
    weights = [0.28]

    # Anillo interior (5 deg) -> radio ~0.7 mm a 8 mm de altura
    a_in = np.deg2rad(5.0)
    s_in, c_in = np.sin(a_in), np.cos(a_in)
    for phi in (0.0, 0.5 * np.pi, np.pi, 1.5 * np.pi):
        rays.append([s_in * np.cos(phi), s_in * np.sin(phi), -c_in])
        weights.append(0.10)

    # Anillo exterior (10 deg) -> radio ~1.4 mm (huella ~2.8 mm a 8 mm de altura)
    a_out = np.deg2rad(10.0)
    s_out, c_out = np.sin(a_out), np.cos(a_out)
    for phi in (0.25 * np.pi, 0.75 * np.pi, 1.25 * np.pi, 1.75 * np.pi):
        rays.append([s_out * np.cos(phi), s_out * np.sin(phi), -c_out])
        weights.append(0.08)

    rays_arr = np.asarray(rays, dtype=np.float64)
    rays_arr /= np.linalg.norm(rays_arr, axis=1, keepdims=True)
    weights_arr = np.asarray(weights, dtype=np.float64)
    weights_arr /= weights_arr.sum()
    return rays_arr, weights_arr


class ElegooLineSensors:
    """Simulador físico de los 3 sensores IR ITR20001 del Elegoo Smart Car V4.0."""

    def __init__(
        self,
        model: mujoco.MjModel,
        floor_texture_path: Optional[Path] = None,
        floor_size_xy: Tuple[float, float] = (4.0, 3.0),
        threshold: int = 550,
        noise_std: float = 8.0,
        optimal_dist_m: float = 0.0075,
        seed: Optional[int] = 42,
    ) -> None:
        self.model = model
        self.floor_w, self.floor_h = floor_size_xy
        self.threshold = threshold
        self.noise_std = noise_std
        self.optimal_dist_m = optimal_dist_m
        self.rng = np.random.default_rng(seed)

        # Cargar mapa de reflectancia (albedo en [0, 1]) desde la textura cargada en MuJoCo o archivo
        if floor_texture_path is None:
            tex_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_TEXTURE, "circuit_floor_tex")
            if tex_id >= 0:
                tex_w = int(model.tex_width[tex_id])
                tex_h = int(model.tex_height[tex_id])
                nch = int(model.tex_nchannel[tex_id])
                adr = int(model.tex_adr[tex_id])
                rgb = (
                    model.tex_data[adr : adr + tex_w * tex_h * nch]
                    .reshape(tex_h, tex_w, nch)[:, :, :3]
                    .astype(np.float32)
                )
            else:
                img = Image.open(DEFAULT_FLOOR_TEX).convert("RGB")
                rgb = np.asarray(img, dtype=np.float32)
        else:
            img = Image.open(floor_texture_path).convert("RGB")
            rgb = np.asarray(img, dtype=np.float32)
        self.reflectance_map = (0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]) / 255.0
        self.tex_h, self.tex_w = self.reflectance_map.shape
        self.default_floor_rho = float(np.median(self.reflectance_map))

        # Resolver IDs de MuJoCo una sola vez
        self.site_ids = {}
        for side in SENSOR_NAMES:
            sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"sensor_{side}")
            if sid < 0:
                raise ValueError(f"No se encontró el site 'sensor_{side}' en el modelo.")
            self.site_ids[side] = sid

        self.floor_geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "circuit_floor")
        self.car_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "car_chassis")

        # Solo intersectar geometría estática del entorno (grupo 0)
        self._geomgroup = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self._geomid_out = np.zeros(1, dtype=np.int32)
        self._normal_out = np.zeros(3, dtype=np.float64)

        self._local_rays, self._ray_weights = _build_cone_rays()

    def _sample_floor_reflectance(self, x_m: float, y_m: float) -> float:
        """Muestrea el albedo [0, 1] del suelo en coordenadas de mundo (x, y) en metros."""
        half_w = self.floor_w * 0.5
        half_h = self.floor_h * 0.5
        if abs(x_m) > half_w or abs(y_m) > half_h:
            return self.default_floor_rho

        px = int(round((x_m + half_w) / self.floor_w * (self.tex_w - 1)))
        py = int(round((half_h - y_m) / self.floor_h * (self.tex_h - 1)))
        px = min(max(px, 0), self.tex_w - 1)
        py = min(max(py, 0), self.tex_h - 1)
        return float(self.reflectance_map[py, px])

    def _distance_response(self, dist_m: float) -> float:
        """Curva física emisor-receptor del ITR20001 (pico en ~7.5 mm, caída >18 mm)."""
        if dist_m <= 1e-4 or dist_m > 0.08:
            return 0.0
        ratio = dist_m / self.optimal_dist_m
        return float((ratio ** 1.6) * np.exp(1.6 * (1.0 - ratio)))

    def read(self, data: mujoco.MjData) -> LineSensorReading:
        """Lanza el cono de rayos IR desde L, M y R y calcula las lecturas ADC (0..1023)."""
        adc: Dict[str, int] = {}
        detected: Dict[str, bool] = {}
        reflection: Dict[str, float] = {}
        distance_m: Dict[str, float] = {}
        origins: Dict[str, np.ndarray] = {}
        hit_points: Dict[str, Optional[np.ndarray]] = {}

        for side in SENSOR_NAMES:
            sid = self.site_ids[side]
            origin = data.site_xpos[sid].copy()
            xmat = data.site_xmat[sid].reshape(3, 3)
            origins[side] = origin

            total_reflected = 0.0
            center_dist = float("inf")
            center_hit: Optional[np.ndarray] = None

            for idx, (local_dir, weight) in enumerate(zip(self._local_rays, self._ray_weights)):
                world_dir = xmat @ local_dir
                dist = float(
                    mujoco.mj_ray(
                        self.model,
                        data,
                        origin,
                        world_dir,
                        self._geomgroup,
                        True,
                        self.car_body_id,
                        self._geomid_out,
                        self._normal_out,
                    )
                )

                if dist > 0.0 and self._geomid_out[0] == self.floor_geom_id:
                    hit = origin + dist * world_dir
                    if idx == 0:
                        center_dist = dist
                        center_hit = hit

                    cos_theta = max(0.0, float(-np.dot(world_dir, self._normal_out)))
                    f_dist = self._distance_response(dist)
                    rho = self._sample_floor_reflectance(float(hit[0]), float(hit[1]))
                    total_reflected += weight * rho * f_dist * cos_theta

            # Polaridad Elegoo V4.0: poca reflexión (negro/aire) -> ADC alto (~850..1005)
            adc_val = 1005.0 - 1420.0 * total_reflected
            if self.noise_std > 0.0:
                adc_val += float(self.rng.normal(0.0, self.noise_std))
            adc_int = int(np.clip(round(adc_val), 0, 1023))

            adc[side] = adc_int
            detected[side] = adc_int >= self.threshold
            reflection[side] = float(total_reflected)
            distance_m[side] = center_dist if np.isfinite(center_dist) else 0.08
            hit_points[side] = center_hit

        return LineSensorReading(
            adc=adc,
            detected=detected,
            reflection=reflection,
            distance_m=distance_m,
            origins=origins,
            hit_points=hit_points,
        )


def draw_ir_beams(
    viewer: "mujoco.viewer.Handle",
    reading: LineSensorReading,
    reset_scene: bool = False,
) -> None:
    """Dibuja los 3 haces IR y puntos de rebote en viewer.user_scn (rojo=línea, verde=suelo)."""
    scn = viewer.user_scn
    if reset_scene:
        scn.ngeom = 0
    identity_mat = np.eye(3, dtype=np.float64).ravel()

    for side in SENSOR_NAMES:
        origin = reading.origins[side]
        hit = reading.hit_points[side]
        if hit is None:
            continue

        # Rojo vivo si detecta línea negra / sin rebote; verde si rebota en baldosa
        rgba = (
            np.array([0.95, 0.15, 0.15, 0.85], dtype=np.float32)
            if reading.detected[side]
            else np.array([0.15, 0.90, 0.30, 0.75], dtype=np.float32)
        )

        # Rayo (línea decorativa sin sombras desde el emisor hasta el punto de rebote)
        if scn.ngeom < scn.maxgeom:
            geom = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_LINE,
                np.zeros(3, dtype=np.float64),
                np.zeros(3, dtype=np.float64),
                identity_mat,
                rgba,
            )
            mujoco.mjv_connector(
                geom,
                mujoco.mjtGeom.mjGEOM_LINE,
                2.5,
                origin,
                hit,
            )
            geom.category = mujoco.mjtCatBit.mjCAT_DECOR
            scn.ngeom += 1

        # Punto luminoso de incidencia en el suelo (~2.8 mm diámetro, sin sombra)
        if scn.ngeom < scn.maxgeom:
            geom = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_SPHERE,
                np.array([0.0016, 0.0, 0.0], dtype=np.float64),
                hit + np.array([0.0, 0.0, 0.0006], dtype=np.float64),
                identity_mat,
                rgba,
            )
            geom.category = mujoco.mjtCatBit.mjCAT_DECOR
            scn.ngeom += 1
