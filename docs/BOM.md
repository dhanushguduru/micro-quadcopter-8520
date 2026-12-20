# Bill of Materials & Mass Budget

Estimated **All-Up Weight (AUW)**: **`74.49 g`** (with 100% solid PLA frame) or **`~66–68 g`** (with 25% slicer infill).

| Component | Qty | Specs / Dimensions | Material | Unit Mass (g) | Total Mass (g) |
| :--- | :---: | :--- | :--- | :---: | :---: |
| **`DroneFrame`** | 1 | `124.43 × 124.43 × 29.00 mm`, `17.495 cm³` | PLA (`1.24 g/cm³`) | 21.69 | 21.69 |
| **Brushed Coreless Motors** | 4 | `8520` (`8.5 × 20 mm`), `65.1 mm` spacing | Steel / Copper | 5.20 | 20.80 |
| **Propellers (CW / CCW)** | 4 | `55 mm` 2-blade (`10.1 mm` tip clearance) | ABS / PC | 0.50 | 2.00 |
| **Flight Controller PCB** | 1 | `esp32s3_brushed_drone` (`40 × 40 mm`) + `XIAO ESP32-S3` + `MPU6050` | FR4 / IC | 14.00 | 14.00 |
| **Battery** | 1 | `1S LiPo` (`14.5 × 30.0 × 5.8 mm` in tray) | LiPo | 14.00 | 14.00 |
| **Wiring Harness** | 1 | 10 × `0.8 mm` spline motor & battery leads | Copper / Silicone | 2.00 | 2.00 |
| **Total AUW** | | | | | **`74.49 g`** |

## Thrust-to-Weight Summary
- **Hover Thrust Required** (including `4.3%` CFD downwash loss): **`0.764 N`** (`0.191 N` / motor)
- **Typical 8520 + 55 mm Max Thrust**: `~0.35–0.45 N` / motor (`1.40–1.80 N` total)
- **Thrust-to-Weight Ratio (TWR)**: **`~1.9:1 – 2.4:1`**
