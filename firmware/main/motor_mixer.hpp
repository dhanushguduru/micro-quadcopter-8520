#pragma once

#include <array>
#include "esp_err.h"

namespace fc {

/// 4-channel 20 kHz LEDC PWM driver and X-quad motor mixer (FR, FL, RL, RR).
class MotorMixer {
public:
    esp_err_t init();
    void apply_mix(float throttle, float tau_roll, float tau_pitch, float tau_yaw, bool armed);
    void disarm();

    [[nodiscard]] const std::array<float, 4>& last_outputs() const { return outputs_; }

private:
    void write_channel(int ch, float norm_duty);
    std::array<float, 4> outputs_{0.0f, 0.0f, 0.0f, 0.0f};
};

}  // namespace fc
