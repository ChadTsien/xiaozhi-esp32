#pragma once

#include <algorithm>
#include <cmath>

class MotorSpeedController {
public:
    void SetTarget(int rpm) {
        if (rpm == target_rpm_) {
            return;
        }
        target_rpm_ = rpm;
        ramp_start_rpm_ = reference_rpm_;
        ramp_elapsed_s_ = 0.0f;
        const float change = rpm - reference_rpm_;
        const float rate = change > 0.0f ? kAccelerationRpmPerSecond : kDecelerationRpmPerSecond;
        // Smoothstep peaks at 1.5 times the average speed change per second.
        ramp_duration_s_ = std::max(0.3f, 1.5f * std::abs(change) / rate);
    }

    float Update(float measured_rpm, float dt) {
        ramp_elapsed_s_ = std::min(ramp_elapsed_s_ + dt, ramp_duration_s_);
        const float t = ramp_elapsed_s_ / ramp_duration_s_;
        const float progress = t * t * (3.0f - 2.0f * t);
        reference_rpm_ = std::lerp(ramp_start_rpm_, static_cast<float>(target_rpm_), progress);

        float requested_duty = 0.0f;
        if (reference_rpm_ > 0.0f) {
            const float error = reference_rpm_ - measured_rpm;
            const float proportional = kProportionalGain * error;
            const float integral = integral_duty_ + kIntegralGain * error * dt;
            // Limit integral windup when the drive reaches full duty.
            const float integral_limit = 1.0f - std::clamp(proportional, 0.0f, 1.0f);
            integral_duty_ = std::clamp(integral, 0.0f, integral_limit);
            requested_duty = std::clamp(proportional + integral_duty_, 0.0f, 1.0f);
        } else {
            integral_duty_ = 0.0f;
        }

        duty_ = std::clamp(requested_duty, duty_ - kDutyFallPerSecond * dt,
                           duty_ + kDutyRisePerSecond * dt);
        return duty_;
    }

    int target_rpm() const { return target_rpm_; }
    float reference_rpm() const { return reference_rpm_; }

private:
    static constexpr float kAccelerationRpmPerSecond = 25.0f;
    static constexpr float kDecelerationRpmPerSecond = 35.0f;
    static constexpr float kProportionalGain = 0.004f;
    static constexpr float kIntegralGain = 0.010f;
    static constexpr float kDutyRisePerSecond = 0.35f;
    static constexpr float kDutyFallPerSecond = 0.65f;

    int target_rpm_ = 0;
    float reference_rpm_ = 0.0f;
    float ramp_start_rpm_ = 0.0f;
    float ramp_elapsed_s_ = 0.0f;
    float ramp_duration_s_ = 0.3f;
    float integral_duty_ = 0.0f;
    float duty_ = 0.0f;
};
