# 8520 Micro Quadcopter

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-4.2%2B-orange.svg)](https://mujoco.org/)
[![CAD](https://img.shields.io/badge/CAD-Fusion%20360%20%7C%20FreeCAD-0696D7.svg)](cad/)
[![FEM & CFD](https://img.shields.io/badge/CAE-CalculiX%20%7C%20OpenFOAM-green.svg)](docs/ANALYSIS.md)
[![CI](https://github.com/dhanushguduru/micro-quadcopter-8520/actions/workflows/ci.yml/badge.svg)](https://github.com/dhanushguduru/micro-quadcopter-8520/actions/workflows/ci.yml)

Open-source **74.9 g** brushed micro quadcopter (`8520` motors, `55 mm` 2-blade propellers, `XIAO ESP32-S3` + `MPU6050` flight stack) featuring a weight-optimized PLA ducted frame (`DroneFrame_Optimized`), full **CalculiX FEM** and **OpenFOAM CFD** validation, and a live **MuJoCo Studio** flight simulation.

![MuJoCo Flight Keyframes](simulation/mujoco/flight_keyframes.png)

## Visual Gallery & Simulation Videos

| Fusion 360 Assembly (Iso) | Fusion 360 Assembly (Top) |
| :---: | :---: |
| ![Fusion 360 Iso](media/fusion_iso.png) | ![Fusion 360 Top](media/fusion_top.png) |

| FreeCAD Optimized Frame (Iso) | FreeCAD 360° Turntable |
| :---: | :---: |
| ![FreeCAD Iso](media/freecad_iso.png) | ![FreeCAD 360° Turntable](media/freecad_turntable.gif) |

| FreeCAD FEM: Static Thrust | FreeCAD FEM: 10G Landing | FreeCAD FEM: Modal Mode 1 |
| :---: | :---: | :---: |
| ![FEM Static Thrust](media/freecad_fem_thrust.png) | ![FEM 10G Impact](media/freecad_fem_impact.png) | ![FEM Modal Mode 1](media/freecad_fem_modal1.png) |

| MuJoCo 7.5s Flight Mission | MuJoCo 360° Turntable |
| :---: | :---: |
| ![MuJoCo Flight Mission](media/mujoco_flight.gif) | ![MuJoCo 360° Turntable](media/mujoco_turntable.gif) |

| Figure-8 Aerobatic Flight (`9.0s`) | 4-Waypoint Square Patrol (`10.0s`) |
| :---: | :---: |
| ![Figure-8 Flight](media/mujoco_figure8.gif) | ![Square Patrol](media/mujoco_square.gif) |

| Crosswind Gust Rejection (`5.5 m/s` gust) | Mid-Air Drop & Recovery (`1.5m` drop) |
| :---: | :---: |
| ![Wind Gust Rejection](media/mujoco_wind_gust.gif) | ![Drop Recovery](media/mujoco_drop_recovery.gif) |

| MuJoCo Hover Render (1280×720) | Full-Res MP4 Videos |
| :---: | :--- |
| ![MuJoCo Hover](media/mujoco_hover.png) | - [Flight Mission (MP4)](media/mujoco_flight.mp4)<br>- [Figure-8 Flight (MP4)](media/mujoco_figure8.mp4)<br>- [Square Patrol (MP4)](media/mujoco_square.mp4)<br>- [Wind Gust Rejection (MP4)](media/mujoco_wind_gust.mp4)<br>- [Drop & Recovery (MP4)](media/mujoco_drop_recovery.mp4)<br>- [360° Turntable Showcase (MP4)](media/mujoco_turntable.mp4) |

---

## Highlights

- **CAD & Assembly**: Full parametric **Fusion 360** assembly (`11` as-built rigid/revolute joints, PLA material) and **FreeCAD** B-Rep exports (`STEP`, `STL`, `3MF`, `F3D`, `FCStd`).
- **Frame Optimization (`25.05 g → 21.69 g` solid PLA)**:
  - `6 × 11 mm` prop-guard lightening windows per duct
  - `3.0 mm` top-deck holes for M2 silicone IMU vibration-damping grommets
  - `0.8 mm` vertical clamping slits on the `8520` motor pods
  - Center-deck (`7 mm`) and battery-tray (`5 mm`) cooling airflow holes
- **Verified Physics**:
  - **FEM (CalculiX)**: `< 0.02%` of PLA yield stress even in a 10G landing; first 8 vibration modes at `617.5–641.4 Hz`.
  - **CFD (OpenFOAM)**: `0.1113 N` drag at `8 m/s` ($C_D A = 0.00289\text{ m}^2$) and `4.3%` hover downwash loss.
  - **MuJoCo Simulation**: Closed-loop cascaded PID flight controller incorporating the exact CAD mass/inertia and OpenFOAM CFD drag/downwash parameters.

---

## Repository Structure

```text
├── .github/workflows/ci.yml                  # Automated MuJoCo model & plugin compilation CI
├── cad/
│   ├── fusion360/droneframe_optimized_assy.f3d
│   ├── freecad/Drone_Optimized.FCStd
│   ├── step/                                 # DroneFrame_Optimized.step & droneframe_optimized_assy.step
│   ├── stl/                                  # 3D-printable frame & assembly component STLs
│   └── 3mf/DroneFrame_Optimized.3mf
├── docs/
│   ├── ANALYSIS.md                           # Full FEM & CFD methodology and results
│   ├── BOM.md                                # Bill of materials & 74.93 g mass budget
│   └── PRINTING.md                           # Slicer & assembly guide
├── simulation/mujoco/
│   ├── build_and_simulate.py                 # Standalone 7.5s flight mission & keyframe renderer
│   ├── drone_model.xml                       # Compiled MJCF model
│   ├── messages.py                           # MuJoCo Studio IPC messages
│   ├── sim_plugin.py                         # MuJoCo Studio SimPlugin (PID + CFD drag + downwash)
│   ├── viewer_plugin.py                      # MuJoCo Studio Dear ImGui flight control UI
│   ├── flight_keyframes.png                  # 5-frame rendered mission sequence
│   └── meshes/                               # STL assets scaled to SI meters (0.001)
├── requirements.txt
├── LICENSE
└── README.md
```

---

## Quick Start (MuJoCo Simulation)

```bash
git clone https://github.com/dhanushguduru/micro-quadcopter-8520.git
cd micro-quadcopter-8520
pip install -r requirements.txt

# Run all 6 MuJoCo scenarios (hover, mission, figure8, square, wind_gust, drop_recovery)
python simulation/mujoco/build_and_simulate.py --scenario all

# Or run a single scenario
python simulation/mujoco/build_and_simulate.py --scenario figure8
```

### Interactive MuJoCo Studio Mode
Launch with the MuJoCo Studio sidecar (`studiod.py --workspace_dir=simulation/mujoco --trust_workspace_plugins`) to access the **8520 Drone Flight Control** panel (Hover, Cruise, Orbit, Auto Mission, Land, CFD toggles, and live IMU/thrust/drag telemetry).

---

## Documentation

- [Bill of Materials & Mass Budget](docs/BOM.md)
- [FEM & CFD Engineering Report](docs/ANALYSIS.md)
- [3D Printing & Assembly Guide](docs/PRINTING.md)

## License

Released under the [MIT License](LICENSE).
