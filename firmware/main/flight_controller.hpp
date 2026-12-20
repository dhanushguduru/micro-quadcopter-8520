#pragma once

#include "biquad_filter.hpp"
#include "motor_mixer.hpp"
#include "mpu6050.hpp"

namespace fc {

struct Setpoint {
    float throttle{0.0f};   // 0.0 .. 1.0
    float roll_rad{0.0f};
    float pitch_rad{0.0f};
    float yaw_rate_rad_s{0.0f};
    bool armed{false};
};

class FlightController {
public:
    esp_err_t init();
    void set_setpoint(const Setpoint& sp) { setpoint_ = sp; }
    void step();  // Called at 500 Hz

private:
    Mpu6050 imu_;
    MotorMixer mixer_;
    Setpoint setpoint_{};

    BiquadFilter gyro_lpf_[3]{};
    BiquadFilter gyro_notch_[3]{};  // Targets 630 Hz frame resonance

    float roll_rad_{0.0f};
    float pitch_rad_{0.0f};
    float roll_int_{0.0f};
    float pitch_int_{0.0f};
};

}  // namespace fc
