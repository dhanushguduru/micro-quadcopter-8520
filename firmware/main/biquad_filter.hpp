#pragma once

#include <cmath>
#include <numbers>

namespace fc {

/// Second-order IIR Biquad filter (Direct Form I) for gyro LPF and FEM notch filtering.
class BiquadFilter {
public:
    void configure_lowpass(float sample_rate_hz, float cutoff_hz) {
        const float omega = 2.0f * std::numbers::pi_v<float> * cutoff_hz / sample_rate_hz;
        const float sn = std::sin(omega);
        const float cs = std::cos(omega);
        const float alpha = sn / std::numbers::sqrt2_v<float>;

        const float a0 = 1.0f + alpha;
        b0_ = ((1.0f - cs) * 0.5f) / a0;
        b1_ = (1.0f - cs) / a0;
        b2_ = b0_;
        a1_ = (-2.0f * cs) / a0;
        a2_ = (1.0f - alpha) / a0;
        reset();
    }

    void configure_notch(float sample_rate_hz, float center_hz, float q) {
        const float omega = 2.0f * std::numbers::pi_v<float> * center_hz / sample_rate_hz;
        const float sn = std::sin(omega);
        const float cs = std::cos(omega);
        const float alpha = sn / (2.0f * q);

        const float a0 = 1.0f + alpha;
        b0_ = 1.0f / a0;
        b1_ = (-2.0f * cs) / a0;
        b2_ = 1.0f / a0;
        a1_ = (-2.0f * cs) / a0;
        a2_ = (1.0f - alpha) / a0;
        reset();
    }

    [[nodiscard]] float apply(float x) {
        const float y = b0_ * x + b1_ * x1_ + b2_ * x2_ - a1_ * y1_ - a2_ * y2_;
        x2_ = x1_;
        x1_ = x;
        y2_ = y1_;
        y1_ = y;
        return y;
    }

    void reset() {
        x1_ = x2_ = y1_ = y2_ = 0.0f;
    }

private:
    float b0_{1.0f}, b1_{0.0f}, b2_{0.0f};
    float a1_{0.0f}, a2_{0.0f};
    float x1_{0.0f}, x2_{0.0f}, y1_{0.0f}, y2_{0.0f};
};

}  // namespace fc
