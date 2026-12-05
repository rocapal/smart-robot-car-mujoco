"""Generador CAD paramétrico (Build123d) para el coche Elegoo Smart Robot Car V4.0.

Construye las piezas en milímetros para mantener precisión geométrica en OpenCASCADE,
exporta los archivos .stl separados por material en assets/meshes/ y convierte
las coordenadas de vértices a metros (SI) para su carga 1:1 en MuJoCo.
"""

from __future__ import annotations

from pathlib import Path
from typing import Iterable, List, Tuple

import numpy as np
from build123d import (
    Align,
    Axis,
    Box,
    BuildPart,
    BuildSketch,
    Circle,
    Cylinder,
    Ellipse,
    Locations,
    Mode,
    Part,
    Plane,
    Rectangle,
    RegularPolygon,
    Rot,
    SlotOverall,
    chamfer,
    export_stl,
    extrude,
    fillet,
)
from build123d.topology import Compound, Shape


ROOT_DIR = Path(__file__).resolve().parent.parent
MESH_DIR = ROOT_DIR / "assets" / "car" / "meshes"

STL_DTYPE = np.dtype(
    [
        ("normal", "<f4", (3,)),
        ("vertices", "<f4", (3, 3)),
        ("attr", "<u2"),
    ]
)

# Coordenadas (x, y) en mm de los 6 separadores entre placas superior e inferior
STANDOFF_XY: List[Tuple[float, float]] = [
    (54.0, 56.0),
    (54.0, -56.0),
    (104.0, 32.0),
    (104.0, -32.0),
    (-108.0, 58.0),
    (-108.0, -58.0),
]


def safe_fillet(shape: Shape, radius: float, edges=None) -> Shape:
    """Aplica fillet de forma segura sin abortar si una arista es degenerada."""
    try:
        target = shape.edges() if edges is None else edges
        return fillet(target, radius)
    except Exception:
        return shape


def safe_chamfer(shape: Shape, length: float, edges=None) -> Shape:
    """Aplica chamfer de forma segura sin abortar si una arista es degenerada."""
    try:
        target = shape.edges() if edges is None else edges
        return chamfer(target, length)
    except Exception:
        return shape


def make_box(
    lx: float,
    ly: float,
    lz: float,
    cx: float = 0.0,
    cy: float = 0.0,
    cz: float = 0.0,
    chamfer_len: float = 0.0,
) -> Shape:
    """Crea una caja centrada en (cx, cy, cz) mm con bisel opcional."""
    part: Shape = Box(lx, ly, lz, align=(Align.CENTER, Align.CENTER, Align.CENTER))
    if chamfer_len > 0.0:
        part = safe_chamfer(part, chamfer_len)
    return part.translate((cx, cy, cz))


def make_cyl_z(radius: float, height: float, cx: float = 0.0, cy: float = 0.0, cz: float = 0.0) -> Part:
    """Crea un cilindro vertical (eje Z) centrado en (cx, cy, cz)."""
    return Cylinder(radius, height, align=(Align.CENTER, Align.CENTER, Align.CENTER)).translate((cx, cy, cz))


def cyl_along_x(radius: float, length: float, cx: float = 0.0, cy: float = 0.0, cz: float = 0.0) -> Part:
    """Crea un cilindro paralelo al eje X centrado en (cx, cy, cz)."""
    return (Rot(0, 90, 0) * Cylinder(radius, length, align=(Align.CENTER, Align.CENTER, Align.CENTER))).translate(
        (cx, cy, cz)
    )


def cyl_along_y(radius: float, length: float, cx: float = 0.0, cy: float = 0.0, cz: float = 0.0) -> Part:
    """Crea un cilindro paralelo al eje Y centrado en (cx, cy, cz)."""
    return (Rot(-90, 0, 0) * Cylinder(radius, length, align=(Align.CENTER, Align.CENTER, Align.CENTER))).translate(
        (cx, cy, cz)
    )


def make_hex_prism_z(across_flats: float, height: float, cx: float = 0.0, cy: float = 0.0, cz: float = 0.0) -> Part:
    """Crea un prisma hexagonal vertical (eje Z) dado su ancho entre caras planas."""
    circumradius = across_flats / np.sqrt(3.0)
    with BuildPart() as part:
        with BuildSketch(Plane.XY.offset(cz - height * 0.5)):
            with Locations((cx, cy)):
                RegularPolygon(radius=circumradius, side_count=6)
        extrude(amount=height)
    return part.part


def export_stl_meters(shapes: Iterable[Shape], filename: str, tol: float = 0.05) -> Tuple[int, np.ndarray]:
    """Exporta formas construidas en mm a STL binario escalado a metros (SI)."""
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    out_path = MESH_DIR / filename
    shape_list = list(shapes)
    compound = shape_list[0] if len(shape_list) == 1 else Compound(children=shape_list)

    export_stl(compound, str(out_path), tolerance=tol, angular_tolerance=0.15)

    with out_path.open("rb") as f:
        header = f.read(80)
        count = int(np.frombuffer(f.read(4), dtype="<u4")[0])
        tris = np.frombuffer(f.read(count * STL_DTYPE.itemsize), dtype=STL_DTYPE).copy()

    tris["vertices"] *= np.float32(0.001)
    with out_path.open("wb") as f:
        f.write(header)
        f.write(np.uint32(count).tobytes())
        f.write(tris.tobytes())

    verts = tris["vertices"].reshape(-1, 3)
    dims = verts.max(axis=0) - verts.min(axis=0)
    print(f"  -> {filename:28s} | {count:6d} tris | size (m): {dims[0]:.3f} x {dims[1]:.3f} x {dims[2]:.3f}")
    return count, dims


# ---------------------------------------------------------------------------
# 1. Placas acrílicas del chasis (superior e inferior)
# ---------------------------------------------------------------------------
def build_single_deck_plate(z_bottom: float) -> Shape:
    """Construye una placa acrílica Elegoo V4.0 de 3 mm de espesor con bordes biselados."""
    with BuildPart() as plate:
        with BuildSketch() as sk:
            # Delantal frontal semi-elíptico (x in [48, 124], ancho 142 mm)
            with Locations((48.0, 0.0)):
                Ellipse(76.0, 71.0)
            with Locations((-10.0, 0.0)):
                Rectangle(116.0, 144.0, mode=Mode.SUBTRACT)
            # Cintura estrecha entre ruedas (x in [-92, +48], ancho 98 mm)
            with Locations((-22.0, 0.0)):
                Rectangle(140.0, 98.0)
            # Plataforma trasera ensanchada (x in [-122, -92], ancho 136 mm)
            with Locations((-107.0, 0.0)):
                Rectangle(30.0, 136.0)

            try:
                fillet(sk.vertices(), 6.5)
            except Exception:
                pass

            # Taladros para separadores de latón
            with Locations(*STANDOFF_XY):
                Circle(1.75, mode=Mode.SUBTRACT)

            # Ranuras de aligeramiento y paso de cables
            with Locations((44.0, 0.0)):
                SlotOverall(30.0, 11.0, rotation=90.0, mode=Mode.SUBTRACT)
            with Locations((-12.0, 27.0), (-12.0, -27.0)):
                SlotOverall(38.0, 9.0, rotation=0.0, mode=Mode.SUBTRACT)
            with Locations((76.0, 26.0), (76.0, -26.0)):
                SlotOverall(24.0, 8.0, rotation=15.0, mode=Mode.SUBTRACT)

        extrude(amount=3.0)

    solid: Shape = plate.part.translate((0.0, 0.0, z_bottom))
    return safe_chamfer(solid, 0.45)


def build_chassis_plates() -> List[Shape]:
    """Genera las placas acrílicas inferior (z=-14..-11) y superior (z=+25..+28)."""
    return [
        build_single_deck_plate(-14.0),
        build_single_deck_plate(25.0),
    ]


# ---------------------------------------------------------------------------
# 2. Separadores hexagonales de latón y tornillería
# ---------------------------------------------------------------------------
def build_standoffs_and_hardware() -> List[Shape]:
    """Genera separadores hexagonales de latón M3, tornillos superiores y tuercas inferiores."""
    parts: List[Shape] = []

    for sx, sy in STANDOFF_XY:
        # Separador principal entre placas (36 mm, z=-11..+25)
        parts.append(make_hex_prism_z(6.0, 36.0, sx, sy, 7.0))
        # Cabeza de tornillo superior (z=+28..+30)
        parts.append(make_cyl_z(2.8, 2.0, sx, sy, 29.0))
        # Tuerca inferior (z=-16.4..-14.0)
        parts.append(make_hex_prism_z(5.5, 2.4, sx, sy, -15.2))

    # 4 separadores cortos (8 mm) bajo la placa Arduino UNO (z=+28..+36)
    for ax, ay in [(-36.0, 22.0), (-36.0, -22.0), (22.0, 22.0), (22.0, -22.0)]:
        parts.append(make_hex_prism_z(5.0, 8.0, ax, ay, 32.0))
        parts.append(make_cyl_z(2.2, 1.5, ax, ay, 46.75))

    # Tuercas de fijación del módulo siguelíneas bajo la placa inferior
    for lx, ly in [(82.0, 23.0), (82.0, -23.0), (108.0, 23.0), (108.0, -23.0)]:
        parts.append(make_hex_prism_z(5.0, 2.0, lx, ly, -18.6))

    return parts


# ---------------------------------------------------------------------------
# 3 y 4. Ruedas (llanta amarilla de 5 radios + neumático negro con tacos)
# ---------------------------------------------------------------------------
def build_wheel_rim() -> List[Shape]:
    """Genera una llanta amarilla de 5 radios centrada en el origen con eje en +Y."""
    with BuildPart() as rim:
        # Aro exterior de la llanta (R_out=26, R_in=22, ancho=24)
        Cylinder(26.0, 24.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        Cylinder(22.0, 24.5, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)

        # Disco interno rebajado con 5 ventanas de aligeramiento
        with Locations((0.0, 0.0, -1.5)):
            Cylinder(22.4, 5.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        for k in range(5):
            ang = np.deg2rad(36.0 + k * 72.0)
            with Locations((13.8 * np.cos(ang), 13.8 * np.sin(ang), -1.5)):
                Cylinder(4.3, 6.0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)

        # Buje central y alojamiento de eje
        Cylinder(7.2, 19.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        with Locations((0.0, 0.0, 1.5)):
            Cylinder(2.5, 21.0, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)

        # 5 radios radiales perfilados hacia la cara exterior (+Z antes de rotar)
        for k in range(5):
            ang_deg = k * 72.0
            with BuildSketch(Plane.XY.offset(-3.0)):
                with Locations((14.2 * np.cos(np.deg2rad(ang_deg)), 14.2 * np.sin(np.deg2rad(ang_deg)))):
                    Rectangle(16.5, 5.0, rotation=ang_deg)
            extrude(amount=11.5)

    rim_part: Shape = safe_chamfer(rim.part, 0.45)
    # Orientar eje Z_local -> +Y (cara exterior hacia +Y)
    return [rim_part.rotate(Axis.X, -90.0)]


def build_wheel_tire() -> List[Shape]:
    """Genera un neumático negro con dibujo/tacos escalonados (R_max=32.5 mm, eje Y)."""
    with BuildPart() as carcass:
        Cylinder(30.8, 26.0, align=(Align.CENTER, Align.CENTER, Align.CENTER))
        Cylinder(25.8, 26.6, align=(Align.CENTER, Align.CENTER, Align.CENTER), mode=Mode.SUBTRACT)
    carcass_solid = safe_chamfer(carcass.part, 0.9)

    # Plantilla de taco de banda de rodadura (sobresale de R=30.0 hasta R=32.5 exacto)
    lug_template = safe_chamfer(
        Box(4.0, 6.2, 9.5, align=(Align.CENTER, Align.CENTER, Align.CENTER)),
        0.55,
    )

    parts: List[Shape] = [carcass_solid]
    num_lugs = 18
    for i in range(num_lugs):
        ang_l = i * (360.0 / num_lugs)
        lug_l = (
            lug_template.rotate(Axis.X, 14.0)
            .translate((30.5, 0.0, 6.8))
            .rotate(Axis.Z, ang_l)
        )
        parts.append(lug_l)

        ang_r = ang_l + (180.0 / num_lugs)
        lug_r = (
            lug_template.rotate(Axis.X, -14.0)
            .translate((30.5, 0.0, -6.8))
            .rotate(Axis.Z, ang_r)
        )
        parts.append(lug_r)

    # Rotar todo el neumático para alinear eje con Y
    return [p.rotate(Axis.X, -90.0) for p in parts]


# ---------------------------------------------------------------------------
# 5. Cajas reductoras amarillas TT
# ---------------------------------------------------------------------------
def build_motors_yellow() -> List[Shape]:
    """Genera las 4 cajas reductoras amarillas TT en la cintura del chasis."""
    parts: List[Shape] = []
    # Delanteras (eje en x=+18, caja x in [0, +37]), traseras (eje en x=-64, caja x in [-83, -46])
    configs = [
        (18.5, 34.0, 48.0),
        (18.5, -34.0, -48.0),
        (-64.5, 34.0, 48.0),
        (-64.5, -34.0, -48.0),
    ]
    axle_xs = [18.0, 18.0, -64.0, -64.0]

    for (gx, gy, collar_y), ax in zip(configs, axle_xs):
        # Cuerpo principal de la reductora TT (37 x 19 x 22.5 mm)
        parts.append(make_box(37.0, 19.0, 22.5, cx=gx, cy=gy, cz=0.25, chamfer_len=0.7))
        # Collarín de salida del eje hacia la llanta
        parts.append(cyl_along_y(4.2, 11.0, cx=ax, cy=collar_y, cz=0.0))
        # Brida trasera de sujeción a placa inferior
        parts.append(make_box(6.0, 23.0, 3.0, cx=gx, cy=gy, cz=-9.5, chamfer_len=0.3))

    return parts


# ---------------------------------------------------------------------------
# 6. Electrónica superior (portapilas, Arduino+shield, mástil y cámara ESP32)
# ---------------------------------------------------------------------------
def build_top_electronics() -> List[Shape]:
    """Genera bloques oscuros superiores: portapilas Elegoo, Arduino/shield y cámara."""
    parts: List[Shape] = []

    # Portapilas trasero 7.4V (x in [-114, -56], y in [-38, +38], z in [+28, +52])
    parts.append(make_box(58.0, 76.0, 22.0, cx=-85.0, cy=0.0, cz=39.0, chamfer_len=1.2))
    # Rebaje superior característico del portapilas Elegoo
    parts.append(make_box(42.0, 68.0, 4.0, cx=-79.0, cy=0.0, cz=50.5, chamfer_len=0.8))

    # Pila Arduino UNO + Shield Elegoo V4.0
    parts.append(make_box(72.0, 54.0, 2.0, cx=-6.0, cy=0.0, cz=37.0, chamfer_len=0.3))
    parts.append(make_box(68.0, 52.0, 2.0, cx=-6.0, cy=0.0, cz=45.0, chamfer_len=0.3))
    # Jack de alimentación y tiras de pines negros
    parts.append(make_box(14.0, 10.0, 10.0, cx=-37.0, cy=-18.0, cz=42.5, chamfer_len=0.4))
    parts.append(make_box(36.0, 5.0, 7.0, cx=-2.0, cy=22.0, cz=49.0, chamfer_len=0.3))
    parts.append(make_box(36.0, 5.0, 7.0, cx=-2.0, cy=-22.0, cz=49.0, chamfer_len=0.3))
    # Bloques de conectores JST y puente de cables central agrupado
    parts.append(make_box(22.0, 34.0, 7.0, cx=8.0, cy=0.0, cz=49.5, chamfer_len=0.4))
    parts.append(make_box(16.0, 18.0, 11.0, cx=-16.0, cy=0.0, cz=51.5, chamfer_len=0.8))
    parts.append(cyl_along_y(7.5, 22.0, cx=24.0, cy=0.0, cz=58.0))

    # Mástil soporte del conjunto servo + ultrasónico + cámara ESP32-WROVER
    parts.append(make_box(6.0, 30.0, 30.0, cx=80.0, cy=0.0, cz=68.0, chamfer_len=0.5))
    parts.append(make_box(12.0, 48.0, 6.0, cx=82.0, cy=0.0, cz=55.0, chamfer_len=0.5))
    # Placa vertical de cámara ESP32-WROVER (z in [82, 126])
    parts.append(make_box(5.0, 28.0, 44.0, cx=80.5, cy=0.0, cz=104.0, chamfer_len=0.8))
    # Módulo óptico de la cámara mirando hacia +X
    parts.append(make_box(5.0, 9.0, 9.0, cx=84.5, cy=0.0, cz=114.5, chamfer_len=0.4))
    parts.append(cyl_along_x(3.2, 4.0, cx=88.0, cy=0.0, cz=114.5))
    # Conector frontal blanco/oscuro inferior de la placa cámara
    parts.append(make_box(4.5, 10.0, 7.0, cx=84.0, cy=0.0, cz=90.0, chamfer_len=0.3))

    return parts


# ---------------------------------------------------------------------------
# 7. Microservo azul SG90 y PCB azul del sensor HC-SR04
# ---------------------------------------------------------------------------
def build_servo_blue() -> List[Shape]:
    """Genera el microservo azul SG90 frontal y el PCB azul del HC-SR04."""
    parts: List[Shape] = []
    # Cuerpo SG90 (23 x 12.5 x 22 mm) sobre la placa superior (z=+28..+50)
    parts.append(make_box(23.0, 12.5, 22.0, cx=82.0, cy=0.0, cz=39.0, chamfer_len=0.5))
    # Pestañas laterales de montaje
    parts.append(make_box(32.0, 12.5, 2.5, cx=82.0, cy=0.0, cz=43.2, chamfer_len=0.3))
    # Torreta cilíndrica superior de engranajes
    parts.append(make_cyl_z(6.0, 4.5, cx=86.5, cy=0.0, cz=52.0))

    # PCB azul del sensor ultrasónico HC-SR04 (45 x 20 x 2 mm) mirando a +X
    parts.append(make_box(2.2, 45.0, 20.0, cx=86.0, cy=0.0, cz=68.0, chamfer_len=0.3))
    return parts


# ---------------------------------------------------------------------------
# 8. Detalles metálicos plateados (HC-SR04, USB-B, motores 130)
# ---------------------------------------------------------------------------
def build_metal_accents() -> List[Shape]:
    """Genera transductores HC-SR04, puerto USB-B y carcasas de motores 130."""
    parts: List[Shape] = []

    # Dos cilindros transductores del HC-SR04 huecos en el frontal (y=+-13, z=68)
    for ty in (13.0, -13.0):
        outer = cyl_along_x(8.0, 12.0, cx=93.0, cy=ty, cz=68.0)
        bore = cyl_along_x(6.2, 3.2, cx=97.6, cy=ty, cz=68.0)
        cup = safe_chamfer(outer - bore, 0.35)
        parts.append(cup)

    # Conector metálico USB-B del Arduino UNO
    parts.append(make_box(14.0, 12.0, 11.0, cx=-36.0, cy=18.0, cz=43.0, chamfer_len=0.4))

    # 4 carcasas metálicas blancas/plateadas de los motores 130
    motor_positions = [
        (49.5, 34.0, 62.5),
        (49.5, -34.0, 62.5),
        (-95.5, 34.0, -108.5),
        (-95.5, -34.0, -108.5),
    ]
    for mx, my, cap_x in motor_positions:
        can = cyl_along_x(9.5, 25.0, cx=mx, cy=my, cz=0.25)
        # Rebaje plano superior/inferior típico de motor 130
        flat = make_box(26.0, 20.0, 15.2, cx=mx, cy=my, cz=0.25)
        parts.append(can & flat)
        # Tapa trasera de cojinete
        parts.append(cyl_along_x(4.2, 3.0, cx=cap_x, cy=my, cz=0.25))

    return parts


# ---------------------------------------------------------------------------
# 9. Placa inferior de 3 sensores ópticos siguelíneas (L, M, R)
# ---------------------------------------------------------------------------
def build_line_sensor_board() -> List[Shape]:
    """Genera la placa LTI-PCB-V1.0 con los 3 bloques sensores L, M, R a ~8 mm del suelo."""
    parts: List[Shape] = []

    # PCB principal (34 x 56 x 1.6 mm) bajo la proa frontal (x=+95, z=-17.6..-16.0)
    parts.append(make_box(34.0, 56.0, 1.6, cx=95.0, cy=0.0, cz=-16.8, chamfer_len=0.25))

    # 4 separadores de montaje a la placa inferior (z=-16.0..-14.0)
    for sx, sy in [(82.0, 23.0), (82.0, -23.0), (108.0, 23.0), (108.0, -23.0)]:
        parts.append(make_cyl_z(2.8, 2.0, cx=sx, cy=sy, cz=-15.0))

    # 3 bloques ópticos ITR20001 (L=+17, M=0, R=-17 mm), cara inferior en z=-24.6 mm (~7.9 mm del suelo)
    for sy in (17.0, 0.0, -17.0):
        block = make_box(10.0, 7.0, 7.0, cx=95.0, cy=sy, cz=-21.1, chamfer_len=0.25)
        # Dos lentes emisor/receptor embutidas en la cara inferior (-Z)
        lens_a = make_cyl_z(1.2, 1.4, cx=93.2, cy=sy, cz=-24.2)
        lens_b = make_cyl_z(1.2, 1.4, cx=96.8, cy=sy, cz=-24.2)
        parts.append(block - lens_a - lens_b)

    # Conector JST de 5 pines en el borde posterior de la placa
    parts.append(make_box(6.0, 14.0, 5.0, cx=81.5, cy=0.0, cz=-20.1, chamfer_len=0.25))

    return parts


def main() -> None:
    print("Generando mallas CAD del Elegoo Smart Robot Car V4.0 (en metros SI)...")
    export_stl_meters(build_chassis_plates(), "chassis_plates.stl", tol=0.04)
    export_stl_meters(build_standoffs_and_hardware(), "standoffs_and_hardware.stl", tol=0.04)
    export_stl_meters(build_wheel_rim(), "wheels_rim.stl", tol=0.03)
    export_stl_meters(build_wheel_tire(), "wheels_tire.stl", tol=0.04)
    export_stl_meters(build_motors_yellow(), "motors_yellow.stl", tol=0.05)
    export_stl_meters(build_top_electronics(), "top_electronics.stl", tol=0.05)
    export_stl_meters(build_servo_blue(), "servo_blue.stl", tol=0.04)
    export_stl_meters(build_metal_accents(), "metal_accents.stl", tol=0.04)
    export_stl_meters(build_line_sensor_board(), "line_sensor_board.stl", tol=0.03)
    print("Exportación completada en assets/car/meshes/.")


if __name__ == "__main__":
    main()
