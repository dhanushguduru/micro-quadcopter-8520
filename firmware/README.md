# 8520 Micro Quadcopter Firmware (ESP-IDF C++20)

Flight controller firmware for the **Seeed Studio XIAO ESP32-S3** using **ESP-IDF v5.x** and **C++20**.

## Hardware Pinout (`config.hpp`)

| Function | PCB Net | XIAO ESP32-S3 Pin | GPIO | Peripheral |
| :--- | :--- | :---: | :---: | :--- |
| **Motor FR (M1, CW)** | `PWM_M1` | `D10` (`J2:6`) | `GPIO9` | LEDC Ch 0 (`20 kHz` PWM) |
| **Motor FL (M4, CCW)** | `PWM_M4` | `D0` (`J1:1`) | `GPIO1` | LEDC Ch 1 (`20 kHz` PWM) |
| **Motor RL (M3, CW)** | `PWM_M3` | `D1` (`J1:2`) | `GPIO2` | LEDC Ch 2 (`20 kHz` PWM) |
| **Motor RR (M2, CCW)** | `PWM_M2` | `D9` (`J2:5`) | `GPIO8` | LEDC Ch 3 (`20 kHz` PWM) |
| **MPU6050 SDA** | `I2C_SDA` | `D4` (`J1:5`) | `GPIO5` | I²C Master (`400 kHz`) |
| **MPU6050 SCL** | `I2C_SCL` | `D5` (`J1:6`) | `GPIO6` | I²C Master (`400 kHz`) |
| **Battery Sense** | `VBAT_ADC` | `D3` (`J1:4`) | `GPIO4` | ADC1 |
| **Status LED** | `STATUS_LED` | `D8` (`J2:4`) | `GPIO7` | GPIO Out |

## Build & Flash (ESP-IDF v5.x)

```bash
cd firmware
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```
