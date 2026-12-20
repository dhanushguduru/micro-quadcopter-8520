# 3D Printing & Assembly Guide

## Recommended Slicer Settings (`DroneFrame_Optimized.3mf` / `.stl`)

| Setting | Recommended Value | Notes |
| :--- | :--- | :--- |
| **Material** | PLA or PLA+ | Verified in FEM/CFD; PETG also works |
| **Layer Height** | `0.16 – 0.20 mm` | Good layer bonding on the `1.2 mm` prop guards |
| **Perimeters / Walls** | `2` (`~0.8 mm`) | Keeps ducts and motor pods strong |
| **Infill** | `20 – 25%` Gyroid | Cuts printed frame weight from `21.69 g` to `~13–15 g` |
| **Supports** | Touching buildplate only (optional) | Lightening windows bridge cleanly (`11 mm` span) |

## Assembly Notes

1. **Motors (`4 × 8520`)**: Slide into the four `8.80 mm` ID motor pods (`0.8 mm` clamping slit on the outer wall). Add a small zip-tie or wrap of Kapton/electrical tape if your printer tolerances are loose.
2. **Flight Stack (`Perfboard_40x40` + `XIAO_ESP32S3` + `MPU6050`)**: Install **M2 silicone vibration-damping grommets** into the four enlarged `3.0 mm` (`r = 1.50 mm`) top-deck holes to isolate the IMU from `~618–641 Hz` frame resonance.
3. **Battery (`1S LiPo`)**: Seat centered in the bottom tray (`19.6 × 16.0 × 7.5 mm`) directly under the CG `(0, 0)`.
4. **Propellers (`55 mm` 2-Blade)**: Match CW/CCW rotation (`FR/RL = CW`, `FL/RR = CCW`) and verify free spin inside the `57.0 mm` ID ducts.
