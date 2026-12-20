# Bill of Materials & Mass Budget

Estimated **All-Up Weight (AUW)**: **`74.93 g`** (with 100% solid PLA frame) or **`~67–69 g`** (with 25% slicer infill).

| Component | Qty | Specs / Dimensions | Material | Unit Mass (g) | Total Mass (g) |
| :--- | :---: | :--- | :--- | :---: | :---: |
| **`DroneFrame_Optimized`** | 1 | `124.43 × 124.43 × 29.00 mm`, `17.495 cm³` | PLA (`1.24 g/cm³`) | 21.69 | 21.69 |
| **Brushed Coreless Motors** | 4 | `8520` (`8.5 × 20 mm`), `65.1 mm` spacing | Steel / Copper | 5.20 | 20.80 |
| **Propellers (CW / CCW)** | 4 | `55 mm` 2-blade (`10.1 mm` tip clearance) | ABS / PC | 0.50 | 2.00 |
| **Flight Controller** | 1 | `Seeed Studio XIAO ESP32-S3` | FR4 / IC | — | — |
| **IMU Sensor** | 1 | `MPU6050 (GY-521)` | FR4 / IC | — | — |
| **Motor Driver** | 1 | `4-Channel MOSFET Driver` | FR4 / IC | — | — |
| **Carrier Board** | 1 | `Perfboard 40 × 40 mm` + headers | FR4 | — | 14.00 *(stack)* |
| **Battery** | 1 | `1S LiPo` (`19.6 × 16.0 × 7.5 mm` bay) | LiPo | 14.00 | 14.00 |
| **Wiring Harness** | 1 | Motor & power leads | Copper / Silicone | 2.44 | 2.44 |
| **Total AUW** | | | | | **`74.93 g`** |

## Thrust-to-Weight Summary
- **Hover Thrust Required** (including `4.3%` CFD downwash loss): **`0.768 N`** (`0.192 N` / motor)
- **Typical 8520 + 55 mm Max Thrust**: `~0.35–0.45 N` / motor (`1.40–1.80 N` total)
- **Thrust-to-Weight Ratio (TWR)**: **`~1.9:1 – 2.4:1`**
