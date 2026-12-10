# Elegoo Smart Robot Car V4.0 — MuJoCo Line-Follower Simulator

**Language:** [Español](README.md) | English

An interactive 3D physics simulator built in **MuJoCo** for developing and testing line-following and obstacle-detection algorithms on the **Elegoo Smart Robot Car V4.0** before deploying them to the real hardware. The simulated environment models the laboratories of the [Escuela de Ingeniería de Fuenlabrada](https://labs.eif.urjc.es/) at [Universidad Rey Juan Carlos](http://www.urjc.es).

| Real Classroom Circuit | MuJoCo Simulation |
| :---: | :---: |
| ![Real Classroom Circuit](assets/media/references/real-circuit-1.jpg) | ![Simulated MuJoCo Circuit](assets/media/previews/mujoco_render_match_real.png) |

The simulator was designed to closely mirror the real laboratory setup shown on the left: the mottled linoleum classroom floor, the warm beige back wall with its grey baseboard and white trim, the `15 mm` black tape closed-loop track, the Elegoo Smart Robot Car V4.0 at true 1:1 scale, and the white-and-yellow cardboard box positioned right behind the robot's starting point so it encounters the obstacle after completing a lap.

> Looking for the technical breakdown of how the infrared and ultrasonic sensors are modeled? See [SENSOR-SIM.md](SENSOR-SIM.md).

---

## Key Features

- **Realistic Classroom Circuit**: Real-world scale (`4.0 m × 3.0 m` lab floor) with textured linoleum tiles, two selectable `15 mm` black tape closed-loop tracks (~`7.3 m` perimeter via `--circuit 1|2`), a classroom back wall with baseboard, and a directional start arrow on Circuit 2.
- **Detailed Elegoo Smart Robot Car V4.0**: 4WD differential-drive robot (`0.65 kg`) modeled at real-world scale with glossy acrylic decks, brass hexagonal standoffs, 5-spoke yellow wheels with treaded rubber tires, yellow TT gearboxes, rear battery pack, Arduino/shield stack, blue SG90 servo, HC-SR04 ultrasonic module, ESP32 camera mast, and the underside 3-channel optical line-tracking board (`L`, `M`, `R`).
- **3-Channel Infrared Line Sensors (`L`, `M`, `R`)**: Behaves like the real Elegoo `LTI-PCB-V1.0` module, outputting Arduino-style `0–1023` values (low on floor, high on black tape or when lifted) and live visual feedback in the 3D viewer.
- **HC-SR04 Ultrasonic Sensor & Movable Cardboard Box**: Detects obstacles ahead (walls and a lightweight `120 g` white-and-yellow cardboard box placed `5 cm` behind the robot's starting position). If the robot hits the box without stopping, the box physically slides when pushed.
- **Built-in Line-Follower Demo**: Includes a simple, standalone rule-based line-following controller (`line_follower.py`) with automatic obstacle stopping (`5–8 cm`), ready to run out of the box or replace with your own algorithm.
- **Multiple Camera Views & Live Toggle Controls**: Switch cameras on the fly (including a low front-facing follow camera showing the underside sensors) and toggle sensor visualizations live with single keystrokes.

---

## Visual Tour

### The Robot (Close-Up)

![Elegoo Smart Robot Car V4.0 Close-Up](assets/media/previews/car_closeup.png)

### Infrared Line-Following Sensors (`L`, `M`, `R`)

Three downward-facing optical sensors sit underneath the front nose of the car (`~8 mm` above the floor), just like on the physical Elegoo kit. In the simulator viewer, each sensor shows its live state directly on the floor:
- **Green**: Floor detected (high reflection, low Arduino reading).
- **Red**: Black line detected or car lifted off the floor (low reflection, high Arduino reading).

![Infrared Line Sensors Front View](assets/media/previews/readme_ir_sensors.png)

### Ultrasonic Sensor (`HC-SR04`) — With and Without an Obstacle

The front-mounted ultrasonic sensor measures distances to obstacles ahead and reports both distance (`cm`) and echo time (`µs`) in real time. In the 3D viewer:
- **Blue lines**: Emitted ultrasonic waves leaving the transmitter (`T`).
- **Red lines & marker**: Returning echoes detected by the receiver (`R`).

**Detecting the cardboard box ahead** (emitted waves in blue, returning echoes in red):

![Ultrasonic Detecting Cardboard Box](assets/media/previews/readme_us_box.png)

**Clear path ahead** (only emitted blue waves, no returning echoes):

![Ultrasonic Clear Path](assets/media/previews/readme_us_open.png)

### Top-Down Circuit View

The cardboard box starts `5 cm` behind the car so the robot can complete a full lap around the circuit and encounter the box head-on along the back straight.

![Circuit Top-Down View](assets/media/previews/mujoco_render_top.png)

### Circuit 2 (`--circuit 2`)

| Real Circuit 2 | MuJoCo Simulation |
| :---: | :---: |
| ![Real Circuit 2](assets/media/references/real-circuit-2.png) | ![Simulated Circuit 2 in MuJoCo](assets/media/previews/mujoco_render_circuit2_match_real.png) |

---

## Project Structure

```text
.
├── run_sim.py                   # Main simulator launcher & interactive 3D viewer
├── line_follower.py             # Simple standalone line-following controller
├── demo.py                      # Minimal ramp-and-ball MuJoCo sanity demo
├── requirements.txt             # Python dependencies
├── SENSOR-SIM.md                # Technical guide to IR & ultrasonic sensor models
├── LICENSE                      # GNU GPL v3.0 license
├── sensors/                     # Reusable sensor library
│   ├── line_sensors.py          # 3-channel IR line sensors (L, M, R)
│   └── ultrasonic_sensor.py     # HC-SR04 ultrasonic sensor
├── scripts/                     # Asset generation scripts
│   ├── generate_textures.py     # Procedural floor & track texture generator
│   ├── generate_car.py          # CAD mesh generator for the Elegoo V4.0
│   └── generate_sensor_plots.py # Generates IR & ultrasonic plots for SENSOR-SIM.md
└── assets/
    ├── scene/                   # MuJoCo scene XMLs & floor/wall textures
    ├── car/                     # Robot MJCF definition & 3D meshes (.stl)
    └── media/                   # Preview screenshots, sensor plots & reference images
```

---

## Download & Installation

### Requirements
- **Linux** (tested with Python 3.14; Python 3.12+ recommended)
- **Python `venv`** and **`pip`**

### 1. Download the repository
```bash
git clone <repository-url>
cd smart-robot-car-mujoco
```

### 2. Create a virtual environment and install dependencies
```bash
python3 -m venv env
source env/bin/activate
pip install -r requirements.txt
```

---

## How to Run

### Launch the interactive simulator
```bash
# Open the circuit and robot in free-camera mode
env/bin/python run_sim.py

# Run with the built-in simple line-follower controller
env/bin/python run_sim.py --follow

# Run on Circuit 2
env/bin/python run_sim.py --circuit 2 --follow

# Follow the robot from the low front camera (shows the 3 IR sensors on the line)
env/bin/python run_sim.py --follow --camera front
```

### Command-line options (`run_sim.py`)

| Flag | Description |
| :--- | :--- |
| `--circuit {1,2}` | Selects which circuit to load: `1` (default) or `2` (alternate layout). |
| `--scene PATH` | Path to a custom scene XML file (overrides `--circuit`). |
| `--follow` | Activates the standalone line-following controller (`line_follower.py`). |
| `--camera {free,oblique,top,start,front}` | Selects the starting camera (`front` follows the robot from the front showing the underside sensors). |
| `--no-us-emit` | Starts with the blue emitted ultrasonic lines hidden. |
| `--no-us-bounce` | Starts with the red ultrasonic echo lines hidden. |
| `--no-sensors` | Disables all sensor visualizations and console telemetry. |
| `--render-preview` | Renders offscreen overview screenshots into `assets/media/previews/` and exits. |

### Interactive Viewer Controls

| Control | Action |
| :--- | :--- |
| **Mouse** (Left / Right / Scroll) | Orbit, pan, and zoom (in `free` camera mode) |
| **`[` / `]`** | Cycle through cameras (`cam_oblique`, `cam_top`, `cam_start`, `cam_car_detail`, `cam_front_low`) |
| **`U`** | Toggle **blue** emitted ultrasonic lines ON / OFF |
| **`B`** | Toggle **red** ultrasonic bounce/echo lines ON / OFF |
| **`I`** | Toggle underside **IR** sensor beams ON / OFF |
| **`Space`** | Pause / resume simulation |
| **`Esc`** | Close the viewer |

### Optional: Regenerate assets
If you want to customize the track or car geometry, you can regenerate the textures and 3D meshes at any time:
```bash
env/bin/python scripts/generate_textures.py
env/bin/python scripts/generate_car.py
env/bin/python scripts/generate_sensor_plots.py
```

---

## Physics & Simulation Parameters

The robot dynamics are defined in [`assets/car/car_arduino.xml`](assets/car/car_arduino.xml) and the environment parameters in [`assets/scene/scene.xml`](assets/scene/scene.xml) and [`assets/scene/circuit.xml`](assets/scene/circuit.xml):

| Category | Parameter | Value | Notes |
| :--- | :--- | :--- | :--- |
| **Mass & Inertia** | Total robot mass | `0.650 kg` | Chassis `0.490 kg` + `4 × 0.040 kg` wheels |
| | Center of mass (CoM) | `(-17.0, 0.0, +15.1) mm` | In chassis local frame (`47.6 mm` above floor); chassis collision/inertia box at `(-15, 0, +20) mm` (`230 × 96 × 60 mm`) |
| **4WD Geometry** | Wheels (collision cylinder) | `Ø 65 mm × 26 mm` | Radius `32.5 mm`, 4 independently driven wheels |
| | Wheelbase / track width | `82 mm` / `134 mm` | Axles at `x = +18 / -64 mm`, wheels at `y = ±67 mm` |
| | Sensor placement | IR: `x=+95, y=±13/0, h=7.9 mm` | Ultrasonic `T/R`: `x=+99, y=∓13, h=100.5 mm` above floor |
| **Motors & Joints** | Actuators | 4× `<velocity>` (`kv = 0.15`) | Independent per-wheel control (`motor_fl/fr/rl/rr`) |
| | Max torque (`forcerange`) | `±0.50 N·m` / wheel | `2.0 N·m` total 4WD (`~15.4 N` tangential force/wheel) |
| | Max speed (`ctrlrange`) | `±25 rad/s` (`~239 RPM`) | Theoretical max linear speed `~0.81 m/s` |
| | Joint dynamics | `damping = 0.002`, `armature = 0.001` | Viscous damping and reflected TT gearbox inertia |
| **Contact & Friction** | Wheel friction (`wheel_*_col`) | `(1.2, 0.005, 0.0001)` | `(sliding, torsional, rolling)`, `condim = 4` |
| | Floor friction (`circuit_floor`) | `(0.95, 0.005, 0.0002)` | Effective MuJoCo wheel–floor friction (elementwise max): `(1.2, 0.005, 0.0002)` |
| | Contact stiffness | `solref=(0.01, 1.0)`, `solimp=(0.95, 0.99, 0.001)` | Firm, critically damped contact (no bounce) |
| **Dynamic Obstacle** | Cardboard box (`cardboard_box`) | `0.120 kg`, `110 × 260 × 160 mm` | Friction `(0.55, 0.005, 0.0002)`, `condim = 4`, acoustics `user=(0.62, 3.8)` |
| **Physics Solver** | Integrator & timestep | `implicitfast`, `dt = 0.002 s` (`500 Hz`) | Gravity `g = (0, 0, -9.81) m/s²` |

---

## License

This project is licensed under the **GNU General Public License v3.0 (GPL-3.0)**. See the [LICENSE](LICENSE) file for details.
