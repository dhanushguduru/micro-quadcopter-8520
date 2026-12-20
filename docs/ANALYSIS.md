# Structural (FEM) & Aerodynamic (CFD) Analysis Report

## 1. Finite Element Analysis (CalculiX 2.23)

- **Mesh**: Netgen 2nd-order tetrahedral mesh (`257,183` nodes, `130,305` volume elements, `79,758` faces).
- **Material**: 3D-printed **PLA** ($E = 3500\text{ MPa}$, $\nu = 0.36$, $\rho = 1240\text{ kg/m}^3$, typical yield $\approx 45\text{–}50\text{ MPa}$).

| Load Case | Boundary Conditions | Max Displacement | Max von Mises Stress | Principal Stress Range |
| :--- | :--- | :---: | :---: | :---: |
| **Static Hover / Max Thrust** | Center electronics deck & battery tray fixed; `2.0 N` total (`0.5 N`/motor) upward on 4 motor sleeves | `0.000006 mm` | `0.0020 MPa` | `-0.0021` to `+0.0017 MPa` |
| **10G Hard Landing** | 4 bottom landing feet (`z = 0`) fixed; `9.5 N` downward (`7.5 N` center + `2.0 N` motors) | `0.000068 mm` | `0.0084 MPa` | `-0.0097` to `+0.0051 MPa` |
| **Modal Frequency (10 Modes)** | Center electronics deck & battery tray fixed | — | — | **Modes 1–4**: `617.54–617.82 Hz`<br>**Modes 5–8**: `640.82–641.35 Hz`<br>**Modes 9–10**: `1156.93–1157.10 Hz` |

### Engineering Takeaways
- **Strength**: Peak stress (`0.0084 MPa` at 10G) is `< 0.02%` of PLA's yield strength, providing ample margin for 3D-printed Z-layer anisotropy and weight-saving cutouts.
- **Vibration**: Modes 1–8 (`~618–641 Hz`) fall within the 2P blade-pass band (`500–1000 Hz` at `15,000–30,000 RPM`). Use M2 silicone grommets on the `3.0 mm` top-deck holes and a gyro low-pass/notch filter around `615–645 Hz`.

| Static Thrust (von Mises) | 10G Landing Impact (von Mises) | Modal Mode 1 (`617.54 Hz`) |
| :---: | :---: | :---: |
| ![FEM Static Thrust](../media/freecad_fem_thrust.png) | ![FEM 10G Impact](../media/freecad_fem_impact.png) | ![FEM Modal Mode 1](../media/freecad_fem_modal1.png) |

---

## 2. Computational Fluid Dynamics (OpenFOAM `simpleFoam`)

- **Mesher**: `snappyHexMesh` (zero skewness/determinant mesh errors).
- **Solver**: Steady incompressible RANS (`k-ω SST`), Air at `20°C` ($\rho = 1.204\text{ kg/m}^3$, $\mu = 1.825 \times 10^{-5}\text{ Pa}\cdot\text{s}$).

| Scenario | Domain & Boundary Conditions | Iterations | Key Forces |
| :--- | :--- | :---: | :--- |
| **Forward Cruise (`8 m/s`, `0°` pitch)** | `480 × 300 × 250 mm` tunnel; `+X` inlet `8 m/s`, `0 Pa` outlet, slip walls | 300 | **Drag ($F_x$)**: `0.1113 N` (`0.1097 N` pressure + `0.0015 N` viscous)<br>**Lift ($F_z$)**: `0.0019 N` |
| **Pitched Cruise (`10 m/s`, `15°` nose-down)** | `10 m/s` inflow tilted `+15°` (`Ux = 9.6593`, `Uz = 2.5882 m/s`) | 300 | **Body-X**: `0.2711 N`, **Body-Z**: `0.0544 N`<br>**Wind-Axis Drag**: `0.2760 N` |
| **Hover Downwash (`4 × 55 mm` rotors)** | `300 × 300 × 300 mm` open box; 4 × `55 mm` rotor disks at `Uz = -6.6 m/s` | 70 | **Frame Download ($F_z$)**: `-0.0431 N` (`~4.3%` thrust blockage) |
