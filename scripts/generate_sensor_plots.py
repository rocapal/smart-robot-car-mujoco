"""Genera gráficas técnicas reales desde el simulador para SENSOR-SIM.md.

Produce en assets/media/plots/:
  1. ir_characteristics.png         : Respuesta en altura y barrido lateral de L, M, R.
  2. ultrasonic_characteristics.png : Energía de eco vs. distancia y barrido angular (pared vs. cartón).
"""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from sensors import ElegooLineSensors, HCSR04Sensor

SCENE_PATH = ROOT_DIR / "assets" / "scene" / "scene.xml"
PLOT_DIR = ROOT_DIR / "assets" / "media" / "plots"


def generate_ir_plot(model: mujoco.MjModel) -> None:
    """Genera ir_characteristics.png con datos reales del simulador MuJoCo."""
    data = mujoco.MjData(model)
    sensors = ElegooLineSensors(model, noise_std=6.0, seed=42)

    car_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "car_freejoint")
    car_qadr = model.jnt_qposadr[car_jid]

    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    base_pos = data.qpos[car_qadr : car_qadr + 3].copy()
    yaw_rad = np.deg2rad(0.0)
    lat_vec = np.array([-np.sin(yaw_rad), np.cos(yaw_rad), 0.0])

    # Panel A: barrido vertical de altura (d = 7.9 mm .. 45 mm)
    dz_vals_mm = np.linspace(0.0, 38.0, 60)
    dists_mm = []
    adc_floor = []
    adc_tape = []
    for dz_mm in dz_vals_mm:
        data.qpos[car_qadr : car_qadr + 3] = base_pos + np.array([0.0, 0.0, dz_mm * 0.001])
        mujoco.mj_forward(model, data)
        r = sensors.read(data)
        dists_mm.append(r.distance_m["M"] * 1000.0)
        adc_floor.append(r.adc["L"])
        adc_tape.append(r.adc["M"])

    # Curva teórica f(d) en 0..45 mm
    d_curve_mm = np.linspace(0.5, 45.0, 200)
    f_curve = [sensors._distance_response(dm * 0.001) for dm in d_curve_mm]

    # Panel B: barrido lateral sobre la cinta de 20 mm (-30 mm .. +30 mm)
    shifts_mm = np.linspace(-30.0, 30.0, 121)
    adc_l, adc_m, adc_r = [], [], []
    for s_mm in shifts_mm:
        data.qpos[car_qadr : car_qadr + 3] = base_pos + (s_mm * 0.001) * lat_vec
        mujoco.mj_forward(model, data)
        r = sensors.read(data)
        adc_l.append(r.adc["L"])
        adc_m.append(r.adc["M"])
        adc_r.append(r.adc["R"])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 4.8), dpi=160)
    fig.patch.set_facecolor("white")

    # --- Panel A ---
    ax1.plot(dists_mm, adc_floor, color="#2563eb", lw=2.2, label="ADC over tile floor (Sensor L)")
    ax1.plot(dists_mm, adc_tape, color="#111827", lw=2.2, label="ADC over black tape (Sensor M)")
    ax1.axhline(550, color="#dc2626", ls="--", lw=1.3, label="Line threshold (550)")
    ax1.axhline(950, color="#d97706", ls=":", lw=1.5, label="Lift-off / Air threshold (950)")
    ax1.axvline(7.9, color="#16a34a", ls="-.", lw=1.3, alpha=0.85, label="Nominal sensor height (7.9 mm)")
    ax1.set_title("A. ITR20001 Height Response (Inverted Elegoo ADC)", fontsize=11, fontweight="bold")
    ax1.set_xlabel("Sensor Height Above Floor d (mm)")
    ax1.set_ylabel("Arduino ADC Reading (0–1023)")
    ax1.set_xlim(0, 45)
    ax1.set_ylim(0, 1060)
    ax1.grid(True, alpha=0.3)

    ax1_r = ax1.twinx()
    ax1_r.plot(d_curve_mm, f_curve, color="#16a34a", lw=1.5, alpha=0.45, label="Optical gain f(d)")
    ax1_r.set_ylabel("Normalized Distance Gain f(d)", color="#15803d")
    ax1_r.set_ylim(0, 1.15)
    ax1_r.tick_params(axis="y", labelcolor="#15803d")

    lines1, labels1 = ax1.get_legend_handles_labels()
    lines2, labels2 = ax1_r.get_legend_handles_labels()
    ax1.legend(lines1 + lines2, labels1 + labels2, loc="lower right", fontsize=8, framealpha=0.92)

    # --- Panel B ---
    ax2.axvspan(-10.0, 10.0, color="#111827", alpha=0.10, label="20 mm black tape region")
    ax2.plot(shifts_mm, adc_l, color="#ef4444", lw=2.0, label="Sensor L (y = +17 mm)")
    ax2.plot(shifts_mm, adc_m, color="#16a34a", lw=2.2, label="Sensor M (y = 0 mm)")
    ax2.plot(shifts_mm, adc_r, color="#2563eb", lw=2.0, label="Sensor R (y = -17 mm)")
    ax2.axhline(550, color="#dc2626", ls="--", lw=1.3, label="Detection threshold (550)")
    ax2.set_title("B. Lateral Sweep Across the 20 mm Black Tape", fontsize=11, fontweight="bold")
    ax2.set_xlabel("Car Lateral Offset Along +Y (mm)")
    ax2.set_ylabel("Arduino ADC Reading (0–1023)")
    ax2.set_xlim(-30, 30)
    ax2.set_ylim(0, 1060)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="lower center", ncol=2, fontsize=8, framealpha=0.92)

    plt.tight_layout()
    out_path = PLOT_DIR / "ir_characteristics.png"
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out_path}")


def generate_ultrasonic_plot(model: mujoco.MjModel) -> None:
    """Genera ultrasonic_characteristics.png comparando pared de yeso vs. caja de cartón."""
    data = mujoco.MjData(model)
    us = HCSR04Sensor(model, seed=104)

    car_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "car_freejoint")
    car_qadr = model.jnt_qposadr[car_jid]
    box_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "cardboard_box_freejoint")
    box_qadr = model.jnt_qposadr[box_jid]

    # Panel A: Energía de eco E = g * R / d^2 vs distancia (incidencia 0 deg)
    d_m = np.linspace(0.15, 4.2, 300)
    e_wall_center = 1.0 * 0.95 / (d_m ** 2)
    e_card_center = 1.0 * 0.62 / (d_m ** 2)
    e_wall_outer = 0.25 * 0.95 / (d_m ** 2)
    e_card_outer = 0.25 * 0.62 / (d_m ** 2)

    # Panel B: Barrido angular real en MuJoCo (0..50 deg a ~50 cm)
    angles_deg = np.arange(0, 52, 2, dtype=np.float64)
    bounces_card = []
    bounces_wall = []

    for ang in angles_deg:
        # Cartón
        mujoco.mj_resetData(model, data)
        data.qpos[car_qadr : car_qadr + 3] = [0.0, 0.0, 0.0325]
        data.qpos[car_qadr + 3 : car_qadr + 7] = [1.0, 0.0, 0.0, 0.0]
        rad = np.deg2rad(ang)
        data.qpos[box_qadr : box_qadr + 3] = [0.65, 0.0, 0.08]
        data.qpos[box_qadr + 3 : box_qadr + 7] = [np.cos(rad / 2), 0.0, 0.0, np.sin(rad / 2)]
        mujoco.mj_forward(model, data)
        r_c = us.read(data, force=True)
        bounces_card.append(len(r_c.bounce_points))

        # Pared de yeso
        mujoco.mj_resetData(model, data)
        data.qpos[box_qadr : box_qadr + 3] = [-1.5, -1.0, 0.08]
        yaw = np.deg2rad(90.0 + ang)
        data.qpos[car_qadr : car_qadr + 3] = [0.0, 0.55, 0.0325]
        data.qpos[car_qadr + 3 : car_qadr + 7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
        mujoco.mj_forward(model, data)
        r_w = us.read(data, force=True)
        bounces_wall.append(len(r_w.bounce_points))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 4.8), dpi=160)
    fig.patch.set_facecolor("white")

    # --- Panel A ---
    ax1.semilogy(d_m, e_wall_center, color="#1d4ed8", lw=2.3, label="Plaster wall (R=0.95) — center ray (0°)")
    ax1.semilogy(d_m, e_card_center, color="#d97706", lw=2.3, label="Cardboard box (R=0.62) — center ray (0°)")
    ax1.semilogy(d_m, e_wall_outer, color="#60a5fa", lw=1.6, ls="--", label="Plaster wall — outer 30° lobe (g=0.25)")
    ax1.semilogy(d_m, e_card_outer, color="#fbbf24", lw=1.6, ls="--", label="Cardboard box — outer 30° lobe (g=0.25)")
    ax1.axhline(us.echo_threshold, color="#dc2626", ls="-.", lw=1.6, label=f"Echo threshold (E = {us.echo_threshold})")

    d_max_wall = np.sqrt(0.95 / us.echo_threshold)
    d_max_card = np.sqrt(0.62 / us.echo_threshold)
    ax1.axvline(d_max_card, color="#d97706", ls=":", lw=1.2)
    ax1.axvline(d_max_wall, color="#1d4ed8", ls=":", lw=1.2)
    ax1.annotate(f"~{d_max_card:.1f} m", xy=(d_max_card, us.echo_threshold), xytext=(d_max_card - 0.55, 0.022),
                 color="#b45309", fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#b45309", lw=1.0))
    ax1.annotate(f"~{d_max_wall:.1f} m", xy=(d_max_wall, us.echo_threshold), xytext=(d_max_wall - 0.35, 0.16),
                 color="#1d4ed8", fontsize=8.5, arrowprops=dict(arrowstyle="->", color="#1d4ed8", lw=1.0))

    ax1.set_title("A. HC-SR04 Echo Energy vs. Distance (Wall vs. Cardboard)", fontsize=11, fontweight="bold")
    ax1.set_xlabel("Target Distance d (m)")
    ax1.set_ylabel("Received Echo Energy E (log scale)")
    ax1.set_xlim(0.15, 4.2)
    ax1.set_ylim(0.01, 60.0)
    ax1.grid(True, which="both", alpha=0.28)
    ax1.legend(loc="upper right", fontsize=7.8, framealpha=0.92)

    # --- Panel B ---
    ax2.plot(angles_deg, bounces_wall, "o-", color="#1d4ed8", ms=4.5, lw=2.0, label="Plaster wall (R=0.95, k=6.0)")
    ax2.plot(angles_deg, bounces_card, "s-", color="#d97706", ms=4.5, lw=2.0, label="Cardboard box (R=0.62, k=3.8)")
    ax2.axvline(23.0, color="#1d4ed8", ls="--", lw=1.2, alpha=0.7, label="Single-ray specular cutoff: wall (23.0°)")
    ax2.axvline(28.5, color="#d97706", ls="--", lw=1.2, alpha=0.7, label="Single-ray specular cutoff: cardboard (28.5°)")
    ax2.set_title("B. Specular Echo Loss Across Target Angle (at ~50 cm)", fontsize=11, fontweight="bold")
    ax2.set_xlabel("Surface Tilt Angle Relative to Sensor Axis (deg)")
    ax2.set_ylabel("Valid Returning Echo Rays (out of 15)")
    ax2.set_xlim(0, 50)
    ax2.set_ylim(-0.6, 15.8)
    ax2.set_yticks(range(0, 16, 3))
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right", fontsize=8, framealpha=0.92)

    plt.tight_layout()
    out_path = PLOT_DIR / "ultrasonic_characteristics.png"
    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out_path}")


def main() -> None:
    PLOT_DIR.mkdir(parents=True, exist_ok=True)
    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    generate_ir_plot(model)
    generate_ultrasonic_plot(model)


if __name__ == "__main__":
    main()
