#include "motor_mixer.hpp"

#include <algorithm>
#include "config.hpp"
#include "driver/ledc.h"

namespace fc {

namespace {
constexpr ledc_channel_t kChannels[4] = {
    LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3
};
constexpr gpio_num_t kPins[4] = {
    config::kMotorPinFR, config::kMotorPinFL, config::kMotorPinRL, config::kMotorPinRR
};
}  // namespace

esp_err_t MotorMixer::init() {
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_cfg.duty_resolution = config::kPwmResolution;
    timer_cfg.timer_num = LEDC_TIMER_0;
    timer_cfg.freq_hz = config::kPwmFreqHz;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    for (int i = 0; i < 4; ++i) {
        ledc_channel_config_t ch_cfg = {};
        ch_cfg.gpio_num = kPins[i];
        ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
        ch_cfg.channel = kChannels[i];
        ch_cfg.timer_sel = LEDC_TIMER_0;
        ch_cfg.duty = 0;
        ch_cfg.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }
    return ESP_OK;
}

void MotorMixer::write_channel(int ch, float norm_duty) {
    const float clamped = std::clamp(norm_duty, 0.0f, 1.0f);
    const uint32_t duty = static_cast<uint32_t>(clamped * static_cast<float>(config::kPwmMaxDuty));
    ledc_set_duty(LEDC_LOW_SPEED_MODE, kChannels[ch], duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, kChannels[ch]);
}

void MotorMixer::apply_mix(float throttle, float tau_roll, float tau_pitch, float tau_yaw, bool armed) {
    if (!armed || throttle < 0.01f) {
        disarm();
        return;
    }

    // X-quad mixer matching MuJoCo SimPlugin CW/CCW reaction torques:
    // FR (+X,-Y, CW), FL (+X,+Y, CCW), RL (-X,+Y, CW), RR (-X,-Y, CCW)
    const float u_fr = throttle - tau_roll - tau_pitch - tau_yaw;
    const float u_fl = throttle + tau_roll - tau_pitch + tau_yaw;
    const float u_rl = throttle + tau_roll + tau_pitch - tau_yaw;
    const float u_rr = throttle - tau_roll + tau_pitch + tau_yaw;

    const float raw[4] = {u_fr, u_fl, u_rl, u_rr};
    for (int i = 0; i < 4; ++i) {
        outputs_[i] = std::clamp(raw[i], config::kMinIdleThrottle, 1.0f);
        write_channel(i, outputs_[i]);
    }
}

void MotorMixer::disarm() {
    for (int i = 0; i < 4; ++i) {
        outputs_[i] = 0.0f;
        write_channel(i, 0.0f);
    }
}

}  // namespace fc
