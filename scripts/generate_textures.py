"""Procedural high-resolution texture generator for the line-follower MuJoCo environment.

Generates:
1. assets/textures/floor_tile_base.png (1024x1024): Seamless, glare-free base lab floor texture.
2. assets/textures/circuit_floor.png (4096x3072): Full 4.00m x 3.00m mosaic floor with the
   closed-loop black tape track and directional start arrow matching Image 1 & Image 2.
3. assets/textures/wall_plaster.png (1024x512): Classroom plaster wall texture matching Image 1.
4. assets/previews/circuit_validation.png: Two-panel top-down metric & perspective comparison preview.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

# ---------------------------------------------------------------------------
# Paths & Real-World Constants
# ---------------------------------------------------------------------------
ROOT_DIR = Path(__file__).resolve().parent.parent
REF_DIR = ROOT_DIR / "assets" / "media" / "references"
TEX_DIR = ROOT_DIR / "assets" / "scene" / "textures"
PREVIEW_DIR = ROOT_DIR / "assets" / "media" / "previews"

FLOOR_REF_PATH = REF_DIR / "floor_ref.jpg"
CIRCUIT_REF_PATH = REF_DIR / "real-circuit-1.jpg"
CIRCUIT2_REF_PATH = REF_DIR / "real-circuit-2.png"

FLOOR_W_M = 4.00
FLOOR_H_M = 3.00
PIXELS_PER_METER = 1024
IMG_W = int(round(FLOOR_W_M * PIXELS_PER_METER))  # 4096
IMG_H = int(round(FLOOR_H_M * PIXELS_PER_METER))  # 3072

TILE_SIZE_M = 0.50
TILE_SIZE_PX = int(round(TILE_SIZE_M * PIXELS_PER_METER))  # 512

LINE_WIDTH_M = 0.015  # 1.5 cm (15 mm) black electrical tape
ARROW_WIDTH_M = 0.015
BACK_WALL_Y_M = 1.15

SEED = 42

# Closed-loop track centerline control polygon matching real-circuit-1.jpg (meters, clockwise)
WAYPOINTS_M = np.array(
    [
        [-0.535, +0.539],  # upper-left S-shoulder climbing to top straight
        [-0.317, +0.613],  # top-left transition
        [-0.085, +0.580],  # top straight (under cardboard box)
        [+0.142, +0.580],  # top straight (under Elegoo car start)
        [+0.373, +0.580],  # top straight (center-right)
        [+0.601, +0.591],  # top straight (right)
        [+0.827, +0.611],  # approaching top-right bend
        [+1.060, +0.614],  # upper-right entry
        [+1.272, +0.526],  # upper-right rounded corner
        [+1.401, +0.325],  # upper-right descending arc
        [+1.419, +0.096],  # right sweeping flank (upper)
        [+1.444, -0.138],  # right-most sweeping apex
        [+1.362, -0.354],  # lower-right descending turn
        [+1.218, -0.542],  # lower-right corner
        [+1.010, -0.648],  # bottom-right exit
        [+0.779, -0.639],  # bottom-right deep straight
        [+0.541, -0.633],  # bottom straight (center-right)
        [+0.331, -0.635],  # approaching tight bottom-center elbow
        [+0.058, -0.633],  # lower bend of tight S-chicane
        [+0.030, -0.348],  # ascending vertical S-chicane leg
        [-0.154, -0.228],  # upper crest of inward bottom-center elbow
        [-0.403, -0.236],  # inner bottom-left ridge
        [-0.611, -0.319],  # descending toward left bulb
        [-0.819, -0.417],  # lower-left sweeping dip
        [-1.040, -0.489],  # bottom of left bulb
        [-1.268, -0.408],  # lower-left outer curve
        [-1.410, -0.212],  # far-left lower arc
        [-1.444, +0.014],  # left-most apex
        [-1.377, +0.249],  # upper-left outer arc
        [-1.162, +0.359],  # top of left bulb
        [-0.935, +0.341],  # upper-left inward saddle
        [-0.697, +0.371],  # entering upper-left shoulder
    ],
    dtype=np.float64,
)

# Closed-loop track centerline control polygon matching real-circuit-2.png (meters, clockwise)
WAYPOINTS_CIRCUIT_2_M = np.array(
    [
        [-1.18, 0.58],   # top-left entry onto back straight
        [-0.70, 0.58],   # back straight (left-mid)
        [-0.15, 0.58],   # back straight (under cardboard box)
        [0.25, 0.58],    # back straight (under Elegoo car)
        [0.75, 0.58],    # back straight (right)
        [1.12, 0.56],    # approaching top-right bend
        [1.38, 0.36],    # upper-right rounded corner
        [1.48, 0.00],    # right-most sweeping apex
        [1.45, -0.36],   # lower-right rounded corner
        [1.24, -0.62],   # bottom-right exit
        [0.86, -0.69],   # bottom-right deep straight
        [0.54, -0.67],   # entering bottom-right S-step upward
        [0.36, -0.52],   # S-step inflection climbing inward
        [0.18, -0.43],   # top of bottom-right S-step
        [-0.12, -0.45],  # bottom-center slight ridge
        [-0.44, -0.52],  # gentle shallow dip (bottom-left-center)
        [-0.82, -0.46],  # bottom-left straight
        [-1.18, -0.45],  # approaching bottom-left corner
        [-1.44, -0.30],  # lower-left rounded corner
        [-1.48, 0.02],   # left-most apex
        [-1.38, 0.38],   # upper-left rounded corner
    ],
    dtype=np.float64,
)

CIRCUITS = {
    "1": {
        "waypoints": WAYPOINTS_M,
        "texture_name": "circuit_floor.png",
        "preview_name": "circuit_validation.png",
        "ref_path": CIRCUIT_REF_PATH,
        "draw_arrow": False,
    },
    "2": {
        "waypoints": WAYPOINTS_CIRCUIT_2_M,
        "texture_name": "circuit2_floor.png",
        "preview_name": "circuit2_validation.png",
        "ref_path": CIRCUIT2_REF_PATH,
        "draw_arrow": True,
    },
}


def meters_to_pixels(pts_m: np.ndarray) -> np.ndarray:
    """Convert world (x, y) meters into north-up image (px, py) pixel coordinates."""
    pts = np.asarray(pts_m, dtype=np.float64)
    px = (pts[..., 0] + FLOOR_W_M / 2.0) * PIXELS_PER_METER
    py = (FLOOR_H_M / 2.0 - pts[..., 1]) * PIXELS_PER_METER
    return np.stack([px, py], axis=-1)


def _raised_cosine_window_2d(size: int, flat_ratio: float = 0.55) -> np.ndarray:
    """Create a 2D separable raised-cosine feather mask with flat interior."""
    t = np.linspace(-1.0, 1.0, size, dtype=np.float32)
    abs_t = np.abs(t)
    w_1d = np.ones(size, dtype=np.float32)
    mask = abs_t > flat_ratio
    u = (abs_t[mask] - flat_ratio) / (1.0 - flat_ratio)
    w_1d[mask] = 0.5 * (1.0 + np.cos(np.pi * np.clip(u, 0.0, 1.0)))
    return np.outer(w_1d, w_1d)


def generate_base_floor_tile(rng: np.random.Generator, out_size: int = 1024) -> np.ndarray:
    """Synthesize a seamless, glare-free 1024x1024 base floor tile from floor_ref.jpg."""
    ref_img = Image.open(FLOOR_REF_PATH).convert("RGB")
    # Crop strictly glare-free, wall-free region: x in [10, 875], y in [195, 410]
    crop_img = ref_img.crop((10, 195, 875, 410))
    crop_arr = np.asarray(crop_img, dtype=np.float32)

    # Estimate low-frequency illumination gradient and normalize toward Image 1's lab floor tone
    low_img = crop_img.filter(ImageFilter.GaussianBlur(radius=65))
    low_arr = np.asarray(low_img, dtype=np.float32)

    crop_mean = crop_arr.mean(axis=(0, 1))
    crop_mean_norm = crop_mean * (138.0 / max(float(crop_mean.mean()), 1.0))
    target_rgb = 0.15 * crop_mean_norm + 0.85 * np.array([148.0, 136.0, 120.0], dtype=np.float32)

    flat = np.clip(crop_arr * (target_rgb / np.maximum(low_arr, 1.0)), 0.0, 255.0)

    # Rescale flattened crop ~1.2x so speckle grain matches 1024 px/m
    flat_img = Image.fromarray(flat.astype(np.uint8), mode="RGB")
    scaled_w = int(round(flat_img.width * 1.2))
    scaled_h = int(round(flat_img.height * 1.2))
    flat_scaled = np.asarray(
        flat_img.resize((scaled_w, scaled_h), resample=Image.Resampling.BICUBIC),
        dtype=np.float32,
    )

    # Variance-preserving toroidal patch quilting on out_size x out_size
    patch_size = 240
    grid_n = 6
    step = out_size / grid_n  # ~170.67 px -> generous overlap with 240 px patches
    win = _raised_cosine_window_2d(patch_size, flat_ratio=0.55)

    accum_rgb = np.zeros((out_size, out_size, 3), dtype=np.float32)
    accum_w = np.zeros((out_size, out_size), dtype=np.float32)
    accum_w2 = np.zeros((out_size, out_size), dtype=np.float32)

    max_y = scaled_h - patch_size
    max_x = scaled_w - patch_size
    if max_y < 1 or max_x < 1:
        raise ValueError(f"Scaled reference crop ({scaled_w}x{scaled_h}) is smaller than patch {patch_size}.")

    for gy in range(grid_n):
        for gx in range(grid_n):
            sy = int(rng.integers(0, max_y))
            sx = int(rng.integers(0, max_x))
            patch = flat_scaled[sy : sy + patch_size, sx : sx + patch_size].copy()

            # Random dihedral transform (90-deg rotations + optional flip)
            k_rot = int(rng.integers(0, 4))
            if k_rot:
                patch = np.rot90(patch, k=k_rot)
            if rng.random() < 0.5:
                patch = np.fliplr(patch)

            # Jittered placement wrapped toroidally
            dy = int(round(gy * step + rng.integers(-16, 17))) % out_size
            dx = int(round(gx * step + rng.integers(-16, 17))) % out_size

            ys = (np.arange(patch_size) + dy) % out_size
            xs = (np.arange(patch_size) + dx) % out_size

            accum_rgb[np.ix_(ys, xs)] += patch * win[..., None]
            accum_w[np.ix_(ys, xs)] += win
            accum_w2[np.ix_(ys, xs)] += win * win

    safe_w = np.maximum(accum_w, 1e-5)
    mean_img = accum_rgb / safe_w[..., None]
    norm_var = np.sqrt(np.maximum(accum_w2, 1e-5)) / safe_w
    base = target_rgb + (mean_img - target_rgb) / np.maximum(norm_var[..., None], 0.55)
    base_u8 = np.clip(base, 0.0, 255.0).astype(np.uint8)

    out_path = TEX_DIR / "floor_tile_base.png"
    Image.fromarray(base_u8, mode="RGB").save(out_path, optimize=True)
    return base_u8.astype(np.float32)


def _smooth_noise_2d(
    rng: np.random.Generator,
    height: int,
    width: int,
    scales_weights: Tuple[Tuple[Tuple[int, int], float], ...],
) -> np.ndarray:
    """Generate zero-mean, unit-ish-scale multi-octave smooth 2D noise via bicubic upsampling."""
    acc = np.zeros((height, width), dtype=np.float32)
    for (gh, gw), weight in scales_weights:
        grid = rng.uniform(-1.0, 1.0, size=(gh, gw)).astype(np.float32)
        up = np.asarray(
            Image.fromarray(grid, mode="F").resize((width, height), resample=Image.Resampling.BICUBIC),
            dtype=np.float32,
        )
        acc += weight * up
    return acc


def build_mosaic_floor(rng: np.random.Generator, base_tile: np.ndarray) -> np.ndarray:
    """Assemble 8x6 0.50m tiles into a 4096x3072 floor with realistic joints and wear."""
    base_h, base_w, _ = base_tile.shape
    canvas = np.empty((IMG_H, IMG_W, 3), dtype=np.float32)

    cols = IMG_W // TILE_SIZE_PX  # 8
    rows = IMG_H // TILE_SIZE_PX  # 6

    for row in range(rows):
        for col in range(cols):
            oy = int(rng.integers(0, base_h))
            ox = int(rng.integers(0, base_w))
            ys = (np.arange(TILE_SIZE_PX) + oy) % base_h
            xs = (np.arange(TILE_SIZE_PX) + ox) % base_w
            tile = base_tile[np.ix_(ys, xs)].copy()

            k_rot = int(rng.integers(0, 4))
            if k_rot:
                tile = np.rot90(tile, k=k_rot)
            if rng.random() < 0.5:
                tile = np.fliplr(tile)

            bright = float(rng.uniform(0.975, 1.025))
            tint = rng.uniform(-2.0, 2.0, size=(1, 1, 3)).astype(np.float32)
            tile = tile * bright + tint

            y0, y1 = row * TILE_SIZE_PX, (row + 1) * TILE_SIZE_PX
            x0, x1 = col * TILE_SIZE_PX, (col + 1) * TILE_SIZE_PX
            canvas[y0:y1, x0:x1] = tile

    # Subtle 1D-modulated tile mosaic joints (juntas) every 512 px
    def seam_profile(length: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        coarse = rng.uniform(0.0, 1.0, size=max(16, length // 64)).astype(np.float32)
        n1d = np.interp(
            np.linspace(0.0, 1.0, length, dtype=np.float32),
            np.linspace(0.0, 1.0, len(coarse), dtype=np.float32),
            coarse,
        )
        c_dark = (0.84 + 0.08 * n1d)[:, None]  # 0.84 .. 0.92
        e_dark = (0.93 + 0.04 * n1d)[:, None]  # 0.93 .. 0.97
        bevel = np.full((length, 1), 1.022, dtype=np.float32)
        return c_dark, e_dark, bevel

    for col in range(1, cols):
        sx = col * TILE_SIZE_PX
        c_dark, e_dark, bevel = seam_profile(IMG_H)
        canvas[:, sx - 2 : sx - 1] *= e_dark[:, None]
        canvas[:, sx - 1 : sx + 1] *= c_dark[:, None]
        canvas[:, sx + 1 : sx + 2] *= e_dark[:, None]
        canvas[:, sx + 2 : sx + 3] *= bevel[:, None]

    for row in range(1, rows):
        sy = row * TILE_SIZE_PX
        c_dark, e_dark, bevel = seam_profile(IMG_W)
        canvas[sy - 2 : sy - 1, :] *= e_dark.T[:, :, None]
        canvas[sy - 1 : sy + 1, :] *= c_dark.T[:, :, None]
        canvas[sy + 1 : sy + 2, :] *= e_dark.T[:, :, None]
        canvas[sy + 2 : sy + 3, :] *= bevel.T[:, :, None]

    # Multi-scale macro wear & subtle warm/cool patina to prevent repetition
    macro_bright = _smooth_noise_2d(
        rng,
        IMG_H,
        IMG_W,
        (((6, 8), 0.022), ((12, 16), 0.015), ((24, 32), 0.010), ((60, 80), 0.006)),
    )
    canvas *= (1.0 + macro_bright)[..., None]

    patina_warm = _smooth_noise_2d(rng, IMG_H, IMG_W, (((8, 10), 1.8), ((20, 26), 1.0)))
    canvas[..., 0] += patina_warm
    canvas[..., 2] -= patina_warm * 0.85

    micro_grain = rng.normal(0.0, 1.4, size=(IMG_H, IMG_W, 1)).astype(np.float32)
    canvas += micro_grain

    return np.clip(canvas, 0.0, 255.0)


def sample_closed_cubic_bspline(
    ctrl_pts: np.ndarray,
    samples_per_span: int = 60,
    num_uniform: int = 1000,
) -> Tuple[np.ndarray, float]:
    """Interpolate a C2-smooth closed cubic B-spline and resample uniformly by arc length."""
    n = len(ctrl_pts)
    raw_pts = []
    ts = np.linspace(0.0, 1.0, samples_per_span, endpoint=False)

    for i in range(n):
        p0 = ctrl_pts[(i - 1) % n]
        p1 = ctrl_pts[i]
        p2 = ctrl_pts[(i + 1) % n]
        p3 = ctrl_pts[(i + 2) % n]

        for t in ts:
            t2 = t * t
            t3 = t2 * t
            pt = (
                (-t3 + 3.0 * t2 - 3.0 * t + 1.0) * p0
                + (3.0 * t3 - 6.0 * t2 + 4.0) * p1
                + (-3.0 * t3 + 3.0 * t2 + 3.0 * t + 1.0) * p2
                + t3 * p3
            ) / 6.0
            raw_pts.append(pt)

    dense = np.asarray(raw_pts, dtype=np.float64)
    closed = np.vstack([dense, dense[0:1]])
    diffs = np.diff(closed, axis=0)
    seg_lens = np.linalg.norm(diffs, axis=1)
    cum_s = np.concatenate([[0.0], np.cumsum(seg_lens)])
    total_len = float(cum_s[-1])

    uniform_s = np.linspace(0.0, total_len, num_uniform, endpoint=False)
    ux = np.interp(uniform_s, cum_s, closed[:, 0])
    uy = np.interp(uniform_s, cum_s, closed[:, 1])
    return np.stack([ux, uy], axis=-1), total_len


def compute_track_metrics(pts_m: np.ndarray, perimeter_m: float) -> dict:
    """Compute bounding box and curvature statistics along the closed centerline."""
    x_min, y_min = pts_m.min(axis=0)
    x_max, y_max = pts_m.max(axis=0)

    # Central finite-difference curvature over periodic loop
    p_prev = np.roll(pts_m, 1, axis=0)
    p_curr = pts_m
    p_next = np.roll(pts_m, -1, axis=0)

    a = p_curr - p_prev
    b = p_next - p_curr
    c = p_next - p_prev

    la = np.linalg.norm(a, axis=1)
    lb = np.linalg.norm(b, axis=1)
    lc = np.linalg.norm(c, axis=1)

    twice_area = np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])
    curvature = (2.0 * twice_area) / np.maximum(la * lb * lc, 1e-9)
    radii = np.where(curvature > 1e-6, 1.0 / curvature, 1e6)

    min_idx = int(np.argmin(radii))
    return {
        "x_min": float(x_min),
        "x_max": float(x_max),
        "y_min": float(y_min),
        "y_max": float(y_max),
        "width_m": float(x_max - x_min),
        "height_m": float(y_max - y_min),
        "perimeter_m": float(perimeter_m),
        "min_radius_m": float(radii[min_idx]),
        "min_radius_xy": (float(pts_m[min_idx, 0]), float(pts_m[min_idx, 1])),
    }


def _compute_segments_sdf(
    segments_px: np.ndarray,
    seg_s0: np.ndarray,
    seg_s1: np.ndarray,
    pad_px: int = 24,
) -> Tuple[np.ndarray, np.ndarray]:
    """Compute exact distance (px) and nearest arc-length parameter for a list of 2D segments."""
    dist2 = np.full((IMG_H, IMG_W), 1e9, dtype=np.float32)
    s_nearest = np.zeros((IMG_H, IMG_W), dtype=np.float32)

    for idx in range(len(segments_px)):
        p0 = segments_px[idx, 0]
        p1 = segments_px[idx, 1]
        x0, y0 = float(p0[0]), float(p0[1])
        x1, y1 = float(p1[0]), float(p1[1])

        bx0 = max(0, int(np.floor(min(x0, x1))) - pad_px)
        bx1 = min(IMG_W, int(np.ceil(max(x0, x1))) + pad_px + 1)
        by0 = max(0, int(np.floor(min(y0, y1))) - pad_px)
        by1 = min(IMG_H, int(np.ceil(max(y0, y1))) + pad_px + 1)
        if bx0 >= bx1 or by0 >= by1:
            continue

        vx = x1 - x0
        vy = y1 - y0
        vv = vx * vx + vy * vy

        xs = np.arange(bx0, bx1, dtype=np.float32)[None, :]
        ys = np.arange(by0, by1, dtype=np.float32)[:, None]

        if vv > 1e-8:
            t = np.clip(((xs - x0) * vx + (ys - y0) * vy) / vv, 0.0, 1.0)
        else:
            t = np.zeros((by1 - by0, bx1 - bx0), dtype=np.float32)

        dx = xs - (x0 + t * vx)
        dy = ys - (y0 + t * vy)
        d2 = dx * dx + dy * dy

        cur_d2 = dist2[by0:by1, bx0:bx1]
        mask = d2 < cur_d2
        if np.any(mask):
            cur_d2[mask] = d2[mask]
            s_val = seg_s0[idx] + t * (seg_s1[idx] - seg_s0[idx])
            s_nearest[by0:by1, bx0:bx1][mask] = s_val[mask]

    return np.sqrt(dist2), s_nearest


def composite_tape(
    rng: np.random.Generator,
    floor_rgb: np.ndarray,
    dist_px: np.ndarray,
    s_nearest: np.ndarray,
    width_m: float,
) -> np.ndarray:
    """Composite realistic PVC black electrical tape onto floor_rgb using an SDF."""
    half_w_px = (width_m * 0.5) * PIXELS_PER_METER

    # Subtle width variation along arc length (+/- 0.35 px) + edge micro-roughness (+/- 0.25 px)
    width_mod = 0.25 * np.sin(s_nearest * 3.7) + 0.12 * np.cos(s_nearest * 11.3)
    edge_rough = _smooth_noise_2d(rng, IMG_H, IMG_W, (((180, 240), 0.25),))
    half_w_field = half_w_px + width_mod + edge_rough

    alpha = np.clip((half_w_field - dist_px) / 1.5 + 0.5, 0.0, 1.0)
    mask = alpha > 1e-4

    # Realistic PVC black tape with subtle sheen along tape and 7% floor texture bleed-through
    tape_rgb = np.empty_like(floor_rgb)
    sheen = 2.5 * np.sin(s_nearest[mask] * 5.2) + 1.0 * np.cos(s_nearest[mask] * 17.0)
    floor_lum = floor_rgb[mask].mean(axis=1)
    floor_dev = floor_lum - 140.0

    tape_rgb[mask, 0] = 23.0 + sheen + 0.07 * floor_dev
    tape_rgb[mask, 1] = 23.0 + sheen + 0.07 * floor_dev
    tape_rgb[mask, 2] = 26.0 + sheen + 0.07 * floor_dev

    out = floor_rgb.copy()
    a = alpha[mask, None]
    out[mask] = out[mask] * (1.0 - a) + np.clip(tape_rgb[mask], 8.0, 55.0) * a
    return out


def render_circuit_track(
    rng: np.random.Generator,
    floor_rgb: np.ndarray,
    track_pts_m: np.ndarray,
    perimeter_m: float,
    draw_arrow: bool = True,
) -> np.ndarray:
    """Render the closed-loop track and optional start directional arrow onto the floor texture."""
    pts_px = meters_to_pixels(track_pts_m)
    n_pts = len(pts_px)
    p0 = pts_px
    p1 = np.roll(pts_px, -1, axis=0)
    segments = np.stack([p0, p1], axis=1)

    s_vals = np.linspace(0.0, perimeter_m, n_pts + 1, dtype=np.float32)
    dist_px, s_nearest = _compute_segments_sdf(segments, s_vals[:-1], s_vals[1:], pad_px=26)
    with_track = composite_tape(rng, floor_rgb, dist_px, s_nearest, LINE_WIDTH_M)

    if not draw_arrow:
        return with_track

    # Render directional black tape arrow north of top straight above the robot (matching real-circuit.png)
    arrow_shaft = np.array([[-0.04, 0.85], [0.22, 0.85]], dtype=np.float64)
    tip = np.array([0.22, 0.85], dtype=np.float64)
    barb_len = 0.065
    angle_rad = np.deg2rad(32.0)
    dx = barb_len * np.cos(angle_rad)
    dy = barb_len * np.sin(angle_rad)
    barb_top = np.array([tip - np.array([dx, -dy]), tip], dtype=np.float64)
    barb_bot = np.array([tip - np.array([dx, dy]), tip], dtype=np.float64)

    arrow_segs_m = np.stack([arrow_shaft, barb_top, barb_bot], axis=0)
    arrow_segs_px = meters_to_pixels(arrow_segs_m)
    a_dist, a_s = _compute_segments_sdf(
        arrow_segs_px,
        np.array([0.0, 0.2, 0.3], dtype=np.float32),
        np.array([0.18, 0.265, 0.365], dtype=np.float32),
        pad_px=22,
    )
    return composite_tape(rng, with_track, a_dist, a_s, ARROW_WIDTH_M)


def generate_wall_plaster(rng: np.random.Generator, width: int = 1024, height: int = 512) -> None:
    """Generate a matte classroom plaster wall texture matching Image 1's back wall."""
    base_rgb = np.array([176.0, 165.0, 130.0], dtype=np.float32)
    wall = np.broadcast_to(base_rgb, (height, width, 3)).copy()

    roller = _smooth_noise_2d(
        rng,
        height,
        width,
        (((8, 16), 3.2), ((24, 48), 2.0), ((96, 192), 1.4)),
    )
    fine = rng.normal(0.0, 1.8, size=(height, width, 1)).astype(np.float32)

    # Gentle vertical gradient: slightly warmer/brighter higher up, subtle AO darkening near bottom
    v_coord = np.linspace(0.0, 1.0, height, dtype=np.float32)[:, None, None]
    ao_factor = 1.02 - 0.10 * (v_coord ** 2.6)

    wall = (wall + roller[..., None] + fine) * ao_factor
    wall_u8 = np.clip(wall, 0.0, 255.0).astype(np.uint8)
    Image.fromarray(wall_u8, mode="RGB").save(TEX_DIR / "wall_plaster.png", optimize=True)


def render_oblique_projection(
    floor_arr: np.ndarray,
    out_w: int = 720,
    out_h: int = 310,
) -> Image.Image:
    """Project circuit_floor.png via backward pinhole homography to match Image 1's perspective."""
    cam_pos = np.array([0.28, -2.02, 0.69], dtype=np.float64)
    look_at = np.array([-0.04, 0.22, 0.05], dtype=np.float64)

    forward = look_at - cam_pos
    forward /= np.linalg.norm(forward)

    # Slight clockwise roll (~2.4 deg) so the back wall gently slopes downward left-to-right
    up_world = np.array([0.042, 0.0, 1.0], dtype=np.float64)
    up_world /= np.linalg.norm(up_world)

    right = np.cross(forward, up_world)
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, forward)

    fov_x_deg = 62.0
    fx = (out_w / 2.0) / np.tan(np.deg2rad(fov_x_deg / 2.0))
    fy = fx
    cx = out_w / 2.0
    cy = out_h / 2.0

    u_grid, v_grid = np.meshgrid(
        np.arange(out_w, dtype=np.float64),
        np.arange(out_h, dtype=np.float64),
    )
    x_cam = (u_grid - cx) / fx
    y_cam = -(v_grid - cy) / fy  # image y goes down

    dirs = (
        forward[None, None, :]
        + x_cam[..., None] * right[None, None, :]
        + y_cam[..., None] * cam_up[None, None, :]
    )

    dz = dirs[..., 2]
    dy = dirs[..., 1]

    # Floor plane z = 0
    t_floor = np.where(dz < -1e-4, -cam_pos[2] / dz, 1e6)
    wx_floor = cam_pos[0] + t_floor * dirs[..., 0]
    wy_floor = cam_pos[1] + t_floor * dirs[..., 1]

    # Back wall plane y = BACK_WALL_Y_M
    t_wall = np.where(dy > 1e-4, (BACK_WALL_Y_M - cam_pos[1]) / dy, 1e6)
    wz_wall = cam_pos[2] + t_wall * dirs[..., 2]

    in_floor = (t_floor > 0.0) & (wy_floor <= BACK_WALL_Y_M)
    px_f = np.clip(
        np.round((wx_floor + FLOOR_W_M / 2.0) * PIXELS_PER_METER).astype(np.int32),
        0,
        IMG_W - 1,
    )
    py_f = np.clip(
        np.round((FLOOR_H_M / 2.0 - wy_floor) * PIXELS_PER_METER).astype(np.int32),
        0,
        IMG_H - 1,
    )

    out_rgb = np.zeros((out_h, out_w, 3), dtype=np.uint8)
    floor_sample = floor_arr[py_f, px_f]

    # Subtle out-of-bounds shade outside 4m x 3m texture
    out_of_tex = (
        (wx_floor < -FLOOR_W_M / 2.0)
        | (wx_floor > FLOOR_W_M / 2.0)
        | (wy_floor < -FLOOR_H_M / 2.0)
    )
    floor_sample[out_of_tex] = np.clip(floor_sample[out_of_tex] * 0.85, 0, 255)

    # Wall & baseboard colors matching Image 1
    wall_rgb = np.zeros((out_h, out_w, 3), dtype=np.float32)
    wall_rgb[:, :] = np.array([166.0, 155.0, 128.0], dtype=np.float32)
    # Slight horizontal warm gradient left->right like Image 1
    grad_x = np.linspace(-14.0, 14.0, out_w, dtype=np.float32)[None, :, None]
    wall_rgb[..., 0] += grad_x[..., 0] * 0.9
    wall_rgb[..., 1] += grad_x[..., 0] * 0.8
    wall_rgb[..., 2] += grad_x[..., 0] * 0.2

    baseboard_mask = (wz_wall >= 0.0) & (wz_wall <= 0.11)
    trim_mask = (wz_wall > 0.11) & (wz_wall <= 0.13)
    wall_rgb[baseboard_mask] = np.array([150.0, 143.0, 140.0], dtype=np.float32)
    wall_rgb[trim_mask] = np.array([196.0, 192.0, 186.0], dtype=np.float32)

    out_rgb[in_floor] = floor_sample[in_floor].astype(np.uint8)
    out_rgb[~in_floor] = np.clip(wall_rgb[~in_floor], 0, 255).astype(np.uint8)
    return Image.fromarray(out_rgb, mode="RGB")


def build_validation_preview(
    floor_u8: np.ndarray,
    track_pts_m: np.ndarray,
    metrics: dict,
    ref_path: Path = CIRCUIT_REF_PATH,
    preview_name: str = "circuit_validation.png",
) -> None:
    """Create a two-panel validation preview comparing top-down metrics and oblique view."""
    canvas_w, canvas_h = 1600, 1340
    bg = Image.new("RGB", (canvas_w, canvas_h), (28, 30, 34))
    draw = ImageDraw.Draw(bg)
    font = ImageFont.load_default()

    # --- Top Panel: Top-Down Metric View ---
    top_w, top_h = 1200, 900
    top_x0, top_y0 = 100, 48
    top_img = Image.fromarray(floor_u8, mode="RGB").resize(
        (top_w, top_h),
        resample=Image.Resampling.LANCZOS,
    )
    bg.paste(top_img, (top_x0, top_y0))

    def m_to_top(xm: float, ym: float) -> Tuple[float, float]:
        px = top_x0 + ((xm + FLOOR_W_M / 2.0) / FLOOR_W_M) * top_w
        py = top_y0 + ((FLOOR_H_M / 2.0 - ym) / FLOOR_H_M) * top_h
        return px, py

    draw.text((top_x0, 16), "Top-Down Metric View (4.00 m x 3.00 m | 4096 x 3072 px)", fill=(240, 240, 240), font=font)

    # 0.50m grid overlay
    for gx in np.arange(-2.0, 2.01, 0.5):
        px, _ = m_to_top(float(gx), 0.0)
        draw.line([(px, top_y0), (px, top_y0 + top_h)], fill=(90, 210, 255), width=1)
        draw.text((px - 14, top_y0 + top_h + 6), f"{gx:+.1f}m", fill=(195, 220, 235), font=font)

    for gy in np.arange(-1.5, 1.51, 0.5):
        _, py = m_to_top(0.0, float(gy))
        draw.line([(top_x0, py), (top_x0 + top_w, py)], fill=(90, 210, 255), width=1)
        draw.text((top_x0 - 48, py - 6), f"{gy:+.1f}m", fill=(195, 220, 235), font=font)

    def draw_label(xy: Tuple[float, float], text: str, fill: Tuple[int, int, int]) -> None:
        lx0, ly0 = int(xy[0]), int(xy[1])
        bbox = draw.textbbox((lx0, ly0), text, font=font)
        draw.rectangle(
            [(bbox[0] - 4, bbox[1] - 2), (bbox[2] + 4, bbox[3] + 2)],
            fill=(24, 26, 30),
        )
        draw.text((lx0, ly0), text, fill=fill, font=font)

    # Planned back wall line (Y = +1.15m)
    _, wall_py = m_to_top(0.0, BACK_WALL_Y_M)
    for sx in range(top_x0, top_x0 + top_w, 22):
        draw.line([(sx, wall_py), (min(sx + 12, top_x0 + top_w), wall_py)], fill=(255, 195, 70), width=3)
    draw_label((top_x0 + 12, wall_py - 20), f"Planned Back Wall (Y = +{BACK_WALL_Y_M:.2f} m)", (255, 210, 90))

    # Track bounding box (dashed cyan/red)
    bx0, by0 = m_to_top(metrics["x_min"], metrics["y_max"])
    bx1, by1 = m_to_top(metrics["x_max"], metrics["y_min"])
    for x in range(int(bx0), int(bx1), 16):
        draw.line([(x, by0), (min(x + 9, bx1), by0)], fill=(255, 90, 90), width=2)
        draw.line([(x, by1), (min(x + 9, bx1), by1)], fill=(255, 90, 90), width=2)
    for y in range(int(by0), int(by1), 16):
        draw.line([(bx0, y), (bx0, min(y + 9, by1))], fill=(255, 90, 90), width=2)
        draw.line([(bx1, y), (bx1, min(y + 9, by1))], fill=(255, 90, 90), width=2)

    # Start position marker at (0.10, 0.58)
    sx, sy = m_to_top(0.10, 0.58)
    draw.ellipse([(sx - 7, sy - 7), (sx + 7, sy + 7)], fill=(50, 230, 120), outline=(10, 40, 20), width=2)
    draw.line([(sx + 10, sy), (sx + 48, sy)], fill=(50, 230, 120), width=3)
    draw_label((sx - 35, sy - 24), "Start (0.10, 0.58)", (90, 255, 150))

    # Min curvature marker
    mx, my = m_to_top(*metrics["min_radius_xy"])
    draw.ellipse([(mx - 7, my - 7), (mx + 7, my + 7)], outline=(255, 100, 100), width=2)
    draw_label((mx + 12, my - 8), f"R_min={metrics['min_radius_m']*100:.1f} cm", (255, 130, 130))

    # Legend box on right side of top panel
    lx, ly = 1320, 48
    draw.rectangle([(lx, ly), (1578, ly + 250)], fill=(38, 42, 48), outline=(110, 120, 135), width=2)
    legend_lines = [
        "CIRCUIT METRICS",
        f"Floor: {FLOOR_W_M:.2f} x {FLOOR_H_M:.2f} m",
        f"Texture: {IMG_W} x {IMG_H} px",
        f"Scale: {PIXELS_PER_METER} px/m",
        f"Tile size: {TILE_SIZE_M:.2f} m (8x6)",
        f"Line width: {LINE_WIDTH_M*100:.1f} cm",
        f"Track X: [{metrics['x_min']:+.2f}, {metrics['x_max']:+.2f}] m",
        f"Track Y: [{metrics['y_min']:+.2f}, {metrics['y_max']:+.2f}] m",
        f"Track Span: {metrics['width_m']:.2f} x {metrics['height_m']:.2f} m",
        f"Perimeter: {metrics['perimeter_m']:.2f} m",
        f"Min Radius: {metrics['min_radius_m']*100:.1f} cm",
        f"Back Wall: Y = +{BACK_WALL_Y_M:.2f} m",
    ]
    for i, line in enumerate(legend_lines):
        color = (120, 220, 255) if i == 0 else (230, 235, 240)
        draw.text((lx + 14, ly + 14 + i * 19), line, fill=color, font=font)

    # --- Bottom Panel: Perspective Match vs Reference Photo ---
    bot_y0 = 995
    pw, ph = 720, 310
    draw.text((60, bot_y0 - 24), f"Reference Photo ({ref_path.name})", fill=(235, 235, 235), font=font)
    draw.text((820, bot_y0 - 24), "Simulated Oblique Projection (Generated texture)", fill=(235, 235, 235), font=font)

    ref_circuit = Image.open(ref_path).convert("RGB").resize((pw, ph), resample=Image.Resampling.LANCZOS)
    oblique_sim = render_oblique_projection(floor_u8, out_w=pw, out_h=ph)

    bg.paste(ref_circuit, (60, bot_y0))
    bg.paste(oblique_sim, (820, bot_y0))

    bg.save(PREVIEW_DIR / preview_name, optimize=True)


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate floor, wall, and circuit track textures.")
    parser.add_argument(
        "--circuit",
        choices=["all", "1", "2"],
        default="all",
        help="Which circuit texture(s) to generate (default: all).",
    )
    args = parser.parse_args()

    TEX_DIR.mkdir(parents=True, exist_ok=True)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)

    rng = np.random.default_rng(SEED)

    print("1/4 Generating seamless glare-free base floor tile (1024x1024)...")
    base_tile = generate_base_floor_tile(rng, out_size=1024)

    print("2/4 Building 4096x3072 8x6 mosaic floor with realistic joints and wear...")
    mosaic_floor = build_mosaic_floor(rng, base_tile)

    print("Generating wall plaster texture...")
    generate_wall_plaster(np.random.default_rng(SEED + 99), width=1024, height=512)

    selected = ["1", "2"] if args.circuit == "all" else [args.circuit]
    for cid in selected:
        cfg = CIRCUITS[cid]
        c_rng = rng if cid == "1" else np.random.default_rng(SEED + int(cid))
        print(f"3/4 [Circuit {cid}] Interpolating closed-loop track and compositing black electrical tape...")
        track_pts_m, perimeter_m = sample_closed_cubic_bspline(cfg["waypoints"])
        metrics = compute_track_metrics(track_pts_m, perimeter_m)

        circuit_rgb = render_circuit_track(
            c_rng,
            mosaic_floor.copy(),
            track_pts_m,
            perimeter_m,
            draw_arrow=cfg["draw_arrow"],
        )
        circuit_u8 = np.clip(circuit_rgb, 0.0, 255.0).astype(np.uint8)
        Image.fromarray(circuit_u8, mode="RGB").save(TEX_DIR / cfg["texture_name"], optimize=True)

        print(f"4/4 [Circuit {cid}] Generating validation preview ({cfg['preview_name']})...")
        build_validation_preview(
            circuit_u8,
            track_pts_m,
            metrics,
            ref_path=cfg["ref_path"],
            preview_name=cfg["preview_name"],
        )

        print(f"\n=== Circuit {cid} & Texture Summary ({cfg['texture_name']}) ===")
        print(f"Floor dimensions : {FLOOR_W_M:.2f} m x {FLOOR_H_M:.2f} m ({IMG_W} x {IMG_H} px @ {PIXELS_PER_METER} px/m)")
        print(f"Tile mosaic      : 8 x 6 tiles of {TILE_SIZE_M:.2f} m ({TILE_SIZE_PX} x {TILE_SIZE_PX} px)")
        print(f"Line width       : {LINE_WIDTH_M*100:.1f} cm ({LINE_WIDTH_M*PIXELS_PER_METER:.1f} px)")
        print(
            f"Track bbox       : X=[{metrics['x_min']:+.3f}, {metrics['x_max']:+.3f}] m, "
            f"Y=[{metrics['y_min']:+.3f}, {metrics['y_max']:+.3f}] m "
            f"({metrics['width_m']:.3f} m x {metrics['height_m']:.3f} m)"
        )
        print(f"Track perimeter  : {metrics['perimeter_m']:.3f} m")
        print(
            f"Min radius curv. : {metrics['min_radius_m']*100:.1f} cm "
            f"at ({metrics['min_radius_xy'][0]:+.2f}, {metrics['min_radius_xy'][1]:+.2f}) m"
        )


if __name__ == "__main__":
    main()
