# Elegoo Smart Robot Car V4.0 — Simulador Siguelíneas en MuJoCo

**Idioma:** Español | [English](README-EN.md)

Simulador físico 3D interactivo desarrollado en **MuJoCo** para programar y probar algoritmos de seguimiento de línea y detección de obstáculos en el **Elegoo Smart Robot Car V4.0** antes de desplegarlos en el hardware real. El entorno simulado corresponde a los laboratorios de la [Escuela de Ingeniería de Fuenlabrada](https://labs.eif.urjc.es/) de la [Universidad Rey Juan Carlos](http://www.urjc.es).

| Circuito real del aula | Simulación en MuJoCo |
| :---: | :---: |
| ![Circuito real del aula](assets/media/references/real-circuit-1.jpg) | ![Circuito simulado en MuJoCo](assets/media/previews/mujoco_render_match_real.png) |

El simulador se ha diseñado para reproducir con fidelidad el entorno real del laboratorio mostrado a la izquierda: el suelo moteado de linóleo del aula, la pared trasera beige con rodapié gris y moldura blanca, el circuito cerrado de cinta negra de `15 mm`, el Elegoo Smart Robot Car V4.0 a escala real 1:1 y la caja de cartón blanca y amarilla colocada justo detrás del punto de partida para que el robot se la encuentre al completar una vuelta.

> ¿Buscas la explicación técnica de cómo se modelan los sensores infrarrojos y el ultrasónico? Consulta [SENSOR-SIM.md](SENSOR-SIM.md).

---

## Características principales

- **Circuito realista de aula**: Escala real (suelo de laboratorio de `4.0 m × 3.0 m`) con losetas de linóleo texturizadas, dos trazados cerrados de cinta negra de `15 mm` (~`7.3 m` de perímetro seleccionables con `--circuit 1|2`), pared trasera con rodapié y flecha direccional de salida en el circuito 2.
- **Elegoo Smart Robot Car V4.0 detallado**: Robot 4WD de tracción diferencial (`0.65 kg`) modelado a escala real con placas acrílicas brillantes, separadores hexagonales de latón, ruedas amarillas de 5 radios con neumáticos de goma con tacos, motorreductores amarillos TT, portapilas trasero, pila Arduino/shield, microservo azul SG90, módulo ultrasónico HC-SR04, mástil de cámara ESP32 y placa óptica inferior siguelíneas de 3 canales (`L`, `M`, `R`).
- **Sensores infrarrojos siguelíneas de 3 canales (`L`, `M`, `R`)**: Se comportan como el módulo real Elegoo `LTI-PCB-V1.0`, devolviendo valores estilo Arduino en el rango `0–1023` (bajos sobre el suelo, altos sobre la cinta negra o al levantar el coche) con visualización en vivo en el visor 3D.
- **Sensor ultrasónico HC-SR04 y caja de cartón desplazable**: Detecta obstáculos al frente (paredes y una caja de cartón blanca y amarilla ligera de `120 g` situada `5 cm` detrás de la posición inicial del robot). Si el coche choca con la caja sin detenerse, esta se desliza físicamente al ser empujada.
- **Controlador siguelíneas integrado**: Incluye un controlador siguelíneas independiente basado en reglas (`line_follower.py`) con parada automática ante obstáculos (`5–8 cm`), listo para ejecutarse tal cual o sustituirse por tu propio algoritmo.
- **Múltiples vistas de cámara y controles en vivo**: Cambia de cámara sobre la marcha (incluida una cámara frontal baja que sigue al coche mostrando los sensores inferiores) y activa o desactiva la visualización de sensores con una sola tecla.

---

## Recorrido visual

### El robot (primer plano)

![Primer plano del Elegoo Smart Robot Car V4.0](assets/media/previews/car_closeup.png)

### Sensores infrarrojos siguelíneas (`L`, `M`, `R`)

Tres sensores ópticos orientados hacia abajo van montados bajo el morro del coche (`~8 mm` sobre el suelo), igual que en el kit físico de Elegoo. En el visor del simulador, cada sensor muestra su estado en tiempo real sobre el suelo:
- **Verde**: Suelo detectado (alta reflexión, lectura Arduino baja).
- **Rojo**: Línea negra detectada o coche levantado del suelo (baja reflexión, lectura Arduino alta).

![Vista frontal de los sensores infrarrojos siguelíneas](assets/media/previews/readme_ir_sensors.png)

### Sensor ultrasónico (`HC-SR04`) — Con y sin obstáculo

El sensor ultrasónico frontal mide la distancia a obstáculos delante del robot y reporta en tiempo real tanto la distancia (`cm`) como el tiempo de eco (`µs`). En el visor 3D:
- **Líneas azules**: Ondas ultrasónicas emitidas desde el transmisor (`T`).
- **Líneas y marcador rojos**: Ecos de retorno detectados por el receptor (`R`).

**Detectando la caja de cartón delante** (ondas emitidas en azul, ecos de retorno en rojo):

![Ultrasónico detectando la caja de cartón](assets/media/previews/readme_us_box.png)

**Camino libre** (solo ondas azules emitidas, sin ecos de retorno):

![Ultrasónico con camino libre](assets/media/previews/readme_us_open.png)

### Vista cenital del circuito

La caja de cartón empieza `5 cm` por detrás del coche para que el robot pueda dar una vuelta completa al circuito y encontrársela de frente en la recta trasera.

![Vista cenital del circuito](assets/media/previews/mujoco_render_top.png)

### Circuito 2 (`--circuit 2`)

| Circuito 2 real | Simulación en MuJoCo |
| :---: | :---: |
| ![Circuito 2 real](assets/media/references/real-circuit-2.png) | ![Circuito 2 simulado en MuJoCo](assets/media/previews/mujoco_render_circuit2_match_real.png) |

---

## Estructura del proyecto

```text
.
├── run_sim.py                   # Lanzador principal del simulador y visor 3D interactivo
├── line_follower.py             # Controlador siguelíneas simple independiente
├── demo.py                      # Demo mínima de rampa y pelota en MuJoCo
├── requirements.txt             # Dependencias de Python
├── SENSOR-SIM.md                # Guía técnica de los modelos de sensores IR y ultrasónico
├── LICENSE                      # Licencia GNU GPL v3.0
├── sensors/                     # Librería reutilizable de sensores
│   ├── line_sensors.py          # Sensores IR siguelíneas de 3 canales (L, M, R)
│   └── ultrasonic_sensor.py     # Sensor ultrasónico HC-SR04
├── scripts/                     # Scripts de generación de assets
│   ├── generate_textures.py     # Generador procedural de texturas de suelo y pista
│   ├── generate_car.py          # Generador de mallas CAD del Elegoo V4.0
│   └── generate_sensor_plots.py # Genera las gráficas IR y US para SENSOR-SIM.md
└── assets/
    ├── scene/                   # XMLs de la escena MuJoCo y texturas de suelo/pared
    ├── car/                     # Definición MJCF del robot y mallas 3D (.stl)
    └── media/                   # Capturas de vista previa, gráficas e imágenes de referencia
```

---

## Descarga e instalación

### Requisitos
- **Linux** (probado con Python 3.14; se recomienda Python 3.12+)
- **Python `venv`** y **`pip`**

### 1. Descargar el repositorio
```bash
git clone <repository-url>
cd smart-robot-car-mujoco
```

### 2. Crear el entorno virtual e instalar dependencias
```bash
python3 -m venv env
source env/bin/activate
pip install -r requirements.txt
```

---

## Cómo ejecutarlo

### Lanzar el simulador interactivo
```bash
# Abrir el circuito y el robot en modo cámara libre
env/bin/python run_sim.py

# Ejecutar con el controlador siguelíneas integrado
env/bin/python run_sim.py --follow

# Ejecutar en el circuito 2
env/bin/python run_sim.py --circuit 2 --follow

# Seguir al robot desde la cámara frontal baja (muestra los 3 sensores IR sobre la línea)
env/bin/python run_sim.py --follow --camera front
```

### Opciones de línea de comandos (`run_sim.py`)

| Opción | Descripción |
| :--- | :--- |
| `--circuit {1,2}` | Selecciona el circuito a cargar: `1` (principal, por defecto) o `2` (circuito alternativo). |
| `--scene PATH` | Ruta a un archivo XML de escena personalizado (sobrescribe `--circuit`). |
| `--follow` | Activa el controlador siguelíneas independiente (`line_follower.py`). |
| `--camera {free,oblique,top,start,front}` | Selecciona la cámara inicial (`front` sigue al robot de frente mostrando los sensores inferiores). |
| `--no-us-emit` | Arranca con las líneas azules emitidas del ultrasónico ocultas. |
| `--no-us-bounce` | Arranca con las líneas rojas de eco del ultrasónico ocultas. |
| `--no-sensors` | Desactiva toda la visualización de sensores y la telemetría por consola. |
| `--render-preview` | Renderiza capturas generales *offscreen* en `assets/media/previews/` y sale. |

### Controles del visor interactivo

| Control | Acción |
| :--- | :--- |
| **Ratón** (Izq. / Der. / Rueda) | Orbitar, desplazar y hacer zoom (en modo cámara `free`) |
| **`[` / `]`** | Alternar entre cámaras (`cam_oblique`, `cam_top`, `cam_start`, `cam_car_detail`, `cam_front_low`) |
| **`U`** | Activar / desactivar líneas **azules** emitidas del ultrasónico |
| **`B`** | Activar / desactivar líneas **rojas** de rebote/eco del ultrasónico |
| **`I`** | Activar / desactivar haces de los sensores **IR** inferiores |
| **`Espacio`** | Pausar / reanudar la simulación |
| **`Esc`** | Cerrar el visor |

### Opcional: Regenerar assets
Si quieres personalizar el trazado o la geometría del coche, puedes regenerar las texturas y mallas 3D en cualquier momento:
```bash
env/bin/python scripts/generate_textures.py
env/bin/python scripts/generate_car.py
env/bin/python scripts/generate_sensor_plots.py
```

---

## Licencia

Este proyecto se distribuye bajo la licencia **GNU General Public License v3.0 (GPL-3.0)**. Consulta el archivo [LICENSE](LICENSE) para más detalles.
