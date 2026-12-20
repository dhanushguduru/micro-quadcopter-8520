# 8520 Micro Quadcopter — CAD, FEM/CFD & MuJoCo Simulation

A 74.9 g 8520-brushed micro quadcopter with 55 mm 2-blade propellers, `XIAO_ESP32S3` + `MPU6050_GY521` flight controller, 4-channel MOSFET driver, and a weight-optimized 3D-printed PLA frame (`DroneFrame_Optimized`).

![MuJoCo Flight Keyframes](simulation/mujoco/flight_keyframes.png)

## Repository Structure

```text
├── cad/
│   ├── fusion360/
│   │   └── droneframe_optimized_assy.f3d     # Full Fusion 360 assembly with 11 as-built joints & PLA material
│   ├── step/
│   │   ├── DroneFrame_Optimized.step         # Optimized frame B-Rep STEP
│   │   └── droneframe_optimized_assy.step    # Full assembly STEP
│   ├── stl/
│   │   ├── DroneFrame_Optimized.stl          # 3D-printable frame (mm)
│   │   ├── fusion_drone_frame_opt.stl        # Fusion 360 exported frame STL
│   │   ├── fusion_battery.stl                # 1S LiPo battery (19.6 x 16.0 x 7.5 mm)
│   │   ├── fusion_wiring.stl                 # Wiring harness
│   │   ├── motors.stl                        # 4x 8520 brushed motors
│   │   ├── electronics.stl                   # Perfboard 40x40, XIAO ESP32-S3, MPU6050, 4Ch driver
│   │   └── prop_*.stl                        # 4x 55 mm 2-blade CW/CCW propellers
│   └── 3mf/
│       └── DroneFrame_Optimized.3mf          # 3MF mesh for 3D printing
└── simulation/
    └── mujoco/
        ├── build_and_simulate.py             # Standalone MuJoCo MjSpec builder & 7.5s flight mission
        ├── drone_model.xml                   # Compiled MJCF model
        ├── messages.py                       # MuJoCo Studio shared messages
        ├── sim_plugin.py                     # MuJoCo Studio SimPlugin (PID + CFD drag + downwash)
        ├── viewer_plugin.py                  # MuJoCo Studio Dear ImGui flight control panel
        ├── flight_keyframes.png              # 5-frame rendered mission sequence
        └── meshes/                           # STL assets used by MuJoCo
```

## Design Specifications

- **Frame**: `DroneFrame_Optimized` — `124.43 × 124.43 × 29.00 mm`, volume `17.495 cm³` (`21.69 g` solid PLA at `1.24 g/cm³`; `~13–15 g` at 25% slicer infill).
  - 6 × `11 mm` lightening windows per prop guard
  - `3.0 mm` (`r = 1.50 mm`) top-deck holes for M2 silicone IMU vibration-damping grommets
  - `0.8 mm` vertical clamping slits on the 4 `8520` motor pods
  - Center-deck (`7 mm`) and battery-tray (`5 mm`) cooling airflow holes
- **Propulsion**: 4 × `8520` brushed motors (`65.1 mm` spacing) + 4 × `55 mm` 2-blade CW/CCW propellers (`10.1 mm` tip-to-tip clearance, `0.0000 mm³` frame intersection).
- **Estimated All-Up Weight (AUW)**: **`74.93 g`** (`21.69 g` frame + `20.80 g` motors + `16.44 g` electronics/wiring + `14.00 g` 1S LiPo + `2.00 g` props).

## FEM & CFD Verification Summary

| Analysis | Solver | Key Result |
| :--- | :--- | :--- |
| **Static Thrust** (`0.5 N`/motor, center fixed) | CalculiX 2.23 (`257k` nodes, PLA) | `0.0020 MPa` max von Mises, `0.000006 mm` max disp |
| **10G Hard Landing** (`9.5 N` total, feet fixed) | CalculiX 2.23 (`257k` nodes, PLA) | `0.0084 MPa` max von Mises, `0.000068 mm` max disp |
| **Modal Vibration** (center fixed) | CalculiX 2.23 (first 10 modes) | Modes 1–8: `617.5–641.4 Hz`; Modes 9–10: `1157 Hz` |
| **Forward Cruise CFD** (`8 m/s`, `0°` pitch) | OpenFOAM `simpleFoam` (`k-ω SST`) | Drag = `0.1113 N` (`~11.3 g`), $C_D A = 0.00289\text{ m}^2$ |
| **Pitched Cruise CFD** (`10 m/s`, `15°` pitch) | OpenFOAM `simpleFoam` (`k-ω SST`) | Wind-axis Drag = `0.2760 N` (`~28.1 g`) |
| **Hover Downwash CFD** (`4 × 55 mm`, `6.6 m/s`) | OpenFOAM `simpleFoam` (`k-ω SST`) | Frame download = `-0.0431 N` (`~4.3%` thrust loss) |

## Running the MuJoCo Simulation

Requires `mujoco >= 4.0.1` and `numpy`:

```bash
# Run standalone 7.5s takeoff -> hover -> cruise -> landing simulation
python simulation/mujoco/build_and_simulate.py
```

Or run interactively in **MuJoCo Studio** (`studiod.py --workspace_dir=simulation/mujoco --trust_workspace_plugins`) to use the **8520 Drone Flight Control** panel (Hover, Cruise, Orbit, Auto Mission, Land, and live IMU/thrust/drag telemetry).

## License

[MIT](LICENSE)
