# 8520 Micro Quadcopter Firmware (ESP-IDF C++20)

Flight controller firmware for the **Seeed Studio XIAO ESP32-S3** using **ESP-IDF v5.x** and **C++20**.

## Hardware Pinout (`config.hpp`)

| Function | XIAO ESP32-S3 Pin | GPIO | Peripheral |
| :--- | :---: | :---: | :--- |
| **Motor FR (CW)** | `D0` | `GPIO1` | LEDC Ch 0 (`20 kHz` PWM) |
| **Motor FL (CCW)** | `D1` | `GPIO2` | LEDC Ch 1 (`20 kHz` PWM) |
| **Motor RL (CW)** | `D2` | `GPIO3` | LEDC Ch 2 (`20 kHz` PWM) |
| **Motor RR (CCW)** | `D3` | `GPIO4` | LEDC Ch 3 (`20 kHz` PWM) |
| **MPU6050 SDA** | `D4` | `GPIO5` | I²C Master (`400 kHz`) |
| **MPU6050 SCL** | `D5` | `GPIO6` | I²C Master (`400 kHz`) |

## Build & Flash (ESP-IDF v5.x)

```bash
cd firmware
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```
