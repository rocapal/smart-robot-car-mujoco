"""Visor y utilidad de renderizado para el entorno MuJoCo del circuito siguelíneas."""

from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

# Seleccionar backend EGL automáticamente en modo offscreen (--render-preview)
if "--render-preview" in sys.argv:
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco
import mujoco.viewer
from PIL import Image

from line_follower import SimpleLineFollower
from sensors import (
    ElegooLineSensors,
    HCSR04Sensor,
    draw_ir_beams,
    draw_ultrasonic_rays,
)


ROOT_DIR = Path(__file__).resolve().parent
CIRCUIT_SCENES = {
    "1": ROOT_DIR / "assets" / "scene" / "scene.xml",
    "2": ROOT_DIR / "assets" / "scene" / "scene_circuit2.xml",
}
DEFAULT_SCENE = CIRCUIT_SCENES["1"]
PREVIEW_DIR = ROOT_DIR / "assets" / "media" / "previews"


def render_previews(model: mujoco.MjModel, data: mujoco.MjData, circuit_id: str = "1") -> None:
    """Renderiza vistas offscreen de alta resolución desde cam_oblique y cam_top."""
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    mujoco.mj_forward(model, data)

    suffix = "" if circuit_id == "1" else f"_circuit{circuit_id}"
    renders = [
        ("cam_oblique", 1280, 720, PREVIEW_DIR / f"mujoco_render{suffix}_oblique.png"),
        ("cam_top", 1280, 960, PREVIEW_DIR / f"mujoco_render{suffix}_top.png"),
    ]

    for cam_name, width, height, out_path in renders:
        renderer = mujoco.Renderer(model, height=height, width=width)
        try:
            renderer.update_scene(data, camera=cam_name)
            pixels = renderer.render()
            Image.fromarray(pixels, mode="RGB").save(out_path, optimize=True)
            print(f"Render guardado: {out_path} ({width}x{height})")
        finally:
            renderer.close()


def launch_interactive_viewer(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera_mode: str,
    show_sensors: bool = True,
    show_us_emit: bool = True,
    show_us_bounce: bool = True,
    follow_line: bool = False,
) -> None:
    """Abre el visor interactivo de MuJoCo con la cámara seleccionada y telemetría IR/US."""
    sensors = ElegooLineSensors(model) if (show_sensors or follow_line) else None
    ultrasonic = HCSR04Sensor(model) if (show_sensors or follow_line) else None
    follower = SimpleLineFollower() if follow_line else None

    vis_flags = {
        "ir": show_sensors,
        "us_emit": show_sensors and show_us_emit,
        "us_bounce": show_sensors and show_us_bounce,
    }

    def on_key(keycode: int) -> None:
        if keycode == ord("U"):
            vis_flags["us_emit"] = not vis_flags["us_emit"]
        elif keycode == ord("B"):
            vis_flags["us_bounce"] = not vis_flags["us_bounce"]
        elif keycode == ord("I"):
            vis_flags["ir"] = not vis_flags["ir"]

    print("Iniciando visor de MuJoCo...")
    print("Controles:")
    print("  - Ratón izq. / der. / rueda : orbitar / desplazar / zoom")
    print("  - '[' y ']'                 : cambiar entre cámaras (cam_oblique, cam_top, cam_start, cam_car_detail, cam_front_low)")
    print("  - U / B / I                 : alternar rayos US emitidos (azul) / rebotes (rojo) / haces IR")
    print("  - Espacio                   : pausar / reanudar simulación")
    print("  - Esc o cerrar ventana      : salir")

    last_print = 0.0
    with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
        if camera_mode == "free":
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            viewer.cam.azimuth = 98.0
            viewer.cam.elevation = -22.0
            viewer.cam.distance = 2.65
            viewer.cam.lookat[:] = [-0.04, 0.15, 0.05]
        else:
            cam_map = {
                "oblique": "cam_oblique",
                "top": "cam_top",
                "start": "cam_start",
                "front": "cam_front_low",
            }
            cam_name = cam_map[camera_mode]
            cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
            if cam_id < 0:
                raise ValueError(f"Cámara '{cam_name}' no encontrada en la escena.")
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
            viewer.cam.fixedcamid = cam_id

        while viewer.is_running():
            step_start = time.perf_counter()
            if sensors is not None:
                reading = sensors.read(data)
                us_reading = ultrasonic.read(data) if ultrasonic is not None else None
                if follower is not None:
                    v_l, v_r = follower.compute(reading, us_reading)
                    data.ctrl[:] = [v_l, v_r, v_l, v_r]

                viewer.user_scn.ngeom = 0
                if vis_flags["ir"]:
                    draw_ir_beams(viewer, reading)
                if us_reading is not None and (vis_flags["us_emit"] or vis_flags["us_bounce"]):
                    draw_ultrasonic_rays(
                        viewer,
                        us_reading,
                        show_emitted=vis_flags["us_emit"],
                        show_bounces=vis_flags["us_bounce"],
                        reset_scene=False,
                    )

                if step_start - last_print >= 0.1:
                    us_str = f" | {us_reading.format_status()}" if us_reading is not None else ""
                    print(f"\rIR: {reading.format_status()}{us_str}     ", end="", flush=True)
                    last_print = step_start

            mujoco.mj_step(model, data)

            viewer.sync()

            elapsed = time.perf_counter() - step_start
            sleep_time = model.opt.timestep - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    if show_sensors:
        print()


def main() -> None:
    parser = argparse.ArgumentParser(description="Arranca el circuito siguelíneas en MuJoCo.")
    parser.add_argument(
        "--circuit",
        choices=sorted(CIRCUIT_SCENES.keys()),
        default="1",
        help="Circuito a cargar: 1 (principal, por defecto) o 2 (circuito alternativo).",
    )
    parser.add_argument(
        "--scene",
        type=Path,
        default=None,
        help="Ruta a un archivo XML de escena personalizado (sobrescribe --circuit).",
    )
    parser.add_argument(
        "--camera",
        choices=["free", "oblique", "top", "start", "front"],
        default="free",
        help="Cámara inicial al abrir el visor interactivo.",
    )
    parser.add_argument(
        "--render-preview",
        action="store_true",
        help="Renderiza capturas offscreen (oblicua y cenital) en assets/previews/ y sale.",
    )
    parser.add_argument(
        "--no-sensors",
        action="store_true",
        help="Desactiva la telemetría y visualización de sensores en el visor.",
    )
    parser.add_argument(
        "--no-us-emit",
        action="store_true",
        help="Oculta al inicio los rayos azules emitidos por el HC-SR04 (alternable con tecla U).",
    )
    parser.add_argument(
        "--no-us-bounce",
        action="store_true",
        help="Oculta al inicio los rayos rojos de rebote del HC-SR04 (alternable con tecla B).",
    )
    parser.add_argument(
        "--follow",
        action="store_true",
        help="Activa el módulo externo siguelíneas (SimpleLineFollower).",
    )
    args = parser.parse_args()

    scene_path = args.scene if args.scene is not None else CIRCUIT_SCENES[args.circuit]
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)

    if args.render_preview:
        render_previews(model, data, circuit_id=args.circuit)
    else:
        launch_interactive_viewer(
            model,
            data,
            args.camera,
            show_sensors=not args.no_sensors,
            show_us_emit=not args.no_us_emit,
            show_us_bounce=not args.no_us_bounce,
            follow_line=args.follow,
        )


if __name__ == "__main__":
    main()
