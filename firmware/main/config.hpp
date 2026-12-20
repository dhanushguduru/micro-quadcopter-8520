#pragma once

#include <cstdint>
#include "driver/gpio.h"
#include "driver/ledc.h"

namespace fc::config {

// Loop timing (matches MuJoCo dt = 0.002 s -> 500 Hz)
inline constexpr float kLoopHz = 500.0f;
inline constexpr float kLoopDt = 1.0f / kLoopHz;
inline constexpr float kSampleRateFor1kHzImu = 1000.0f;

// Seeed Studio XIAO ESP32-S3 I2C pins for MPU6050 (GY-521)
inline constexpr gpio_num_t kI2cSdaPin = GPIO_NUM_5;   // D4
inline constexpr gpio_num_t kI2cSclPin = GPIO_NUM_6;   // D5
inline constexpr uint32_t kI2cFreqHz = 400'000;
inline constexpr uint8_t kMpu6050Addr = 0x68;

// 4-Channel Brushed MOSFET Driver PWM pins (X-quad layout)
// FR: +X,-Y (CW), FL: +X,+Y (CCW), RL: -X,+Y (CW), RR: -X,-Y (CCW)
inline constexpr gpio_num_t kMotorPinFR = GPIO_NUM_1;   // D0
inline constexpr gpio_num_t kMotorPinFL = GPIO_NUM_2;   // D1
inline constexpr gpio_num_t kMotorPinRL = GPIO_NUM_3;   // D2
inline constexpr gpio_num_t kMotorPinRR = GPIO_NUM_4;   // D3

inline constexpr uint32_t kPwmFreqHz = 20'000;          // 20 kHz silent brushed PWM
inline constexpr ledc_timer_bit_t kPwmResolution = LEDC_TIMER_10_BIT;
inline constexpr uint32_t kPwmMaxDuty = (1U << 10) - 1U;

// IMU filtering (Notch targets 617.5–641.4 Hz frame resonance from CalculiX modal FEM)
inline constexpr float kGyroLpfCutoffHz = 90.0f;
inline constexpr float kFrameNotchCenterHz = 630.0f;
inline constexpr float kFrameNotchQ = 4.0f;

// Complementary attitude filter
inline constexpr float kAccelTrustAlpha = 0.02f;

// Attitude PID gains (normalized thrust units 0..1)
inline constexpr float kRollPitchKp = 0.45f;
inline constexpr float kRollPitchKi = 0.04f;
inline constexpr float kRollPitchKd = 0.08f;
inline constexpr float kYawKp = 0.30f;
inline constexpr float kYawKd = 0.05f;

// Safety limits
inline constexpr float kMaxTiltCutoffDeg = 55.0f;
inline constexpr float kMinIdleThrottle = 0.04f;

}  // namespace fc::config
