#include "flight_controller.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include "config.hpp"
#include "esp_log.h"

namespace fc {

namespace {
constexpr const char* kTag = "FC";
constexpr float kRadToDeg = 180.0f / std::numbers::pi_v<float>;
}  // namespace

esp_err_t FlightController::init() {
    ESP_ERROR_CHECK(imu_.init());
    ESP_ERROR_CHECK(imu_.calibrate(500));
    ESP_ERROR_CHECK(mixer_.init());
    mixer_.disarm();

    for (int i = 0; i < 3; ++i) {
        gyro_lpf_[i].configure_lowpass(config::kLoopHz, config::kGyroLpfCutoffHz);
        // Note: 630 Hz notch is active when IMU is sampled >= 1.5 kHz; at 500 Hz loop LPF attenuates aliased harmonics
        gyro_notch_[i].configure_notch(config::kSampleRateFor1kHzImu * 2.0f, config::kFrameNotchCenterHz, config::kFrameNotchQ);
    }

    ESP_LOGI(kTag, "FlightController initialized (500 Hz loop, 20 kHz PWM)");
    return ESP_OK;
}

void FlightController::step() {
    ImuSample raw{};
    if (imu_.read(raw) != ESP_OK) {
        mixer_.disarm();
        return;
    }

    // Filter gyro rates
    float gyro[3]{};
    for (int i = 0; i < 3; ++i) {
        gyro[i] = gyro_lpf_[i].apply(raw.gyro_rad_s[i]);
    }

    // Complementary attitude estimation
    const float acc_roll = std::atan2(raw.accel_g[1], raw.accel_g[2]);
    const float acc_pitch = std::atan2(-raw.accel_g[0], std::hypot(raw.accel_g[1], raw.accel_g[2]));

    roll_rad_ = (1.0f - config::kAccelTrustAlpha) * (roll_rad_ + gyro[0] * config::kLoopDt)
              + config::kAccelTrustAlpha * acc_roll;
    pitch_rad_ = (1.0f - config::kAccelTrustAlpha) * (pitch_rad_ + gyro[1] * config::kLoopDt)
               + config::kAccelTrustAlpha * acc_pitch;

    // Tilt safety cutoff
    if (std::abs(roll_rad_) * kRadToDeg > config::kMaxTiltCutoffDeg ||
        std::abs(pitch_rad_) * kRadToDeg > config::kMaxTiltCutoffDeg) {
        setpoint_.armed = false;
        mixer_.disarm();
        return;
    }

    if (!setpoint_.armed) {
        roll_int_ = 0.0f;
        pitch_int_ = 0.0f;
        mixer_.disarm();
        return;
    }

    const float err_roll = setpoint_.roll_rad - roll_rad_;
    const float err_pitch = setpoint_.pitch_rad - pitch_rad_;
    const float err_yaw_rate = setpoint_.yaw_rate_rad_s - gyro[2];

    roll_int_ = std::clamp(roll_int_ + err_roll * config::kLoopDt, -0.25f, 0.25f);
    pitch_int_ = std::clamp(pitch_int_ + err_pitch * config::kLoopDt, -0.25f, 0.25f);

    const float tau_roll = config::kRollPitchKp * err_roll + config::kRollPitchKi * roll_int_ - config::kRollPitchKd * gyro[0];
    const float tau_pitch = config::kRollPitchKp * err_pitch + config::kRollPitchKi * pitch_int_ - config::kRollPitchKd * gyro[1];
    const float tau_yaw = config::kYawKp * err_yaw_rate;

    mixer_.apply_mix(setpoint_.throttle, tau_roll, tau_pitch, tau_yaw, true);
}

}  // namespace fc
