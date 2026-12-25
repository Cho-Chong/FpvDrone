#pragma once

#include <array>
#include <algorithm>

namespace Sim
{

/**
 * TEST-ONLY reference rate controller + X mixer (Betaflight M1..M4 numbering, FRD, roll+ = right wing down,
 * pitch+ = nose up, yaw+ = clockwise from above). This is NOT the flight firmware: the real PID/mixer is
 * yours. It exists so the simulator can close the loop around the REAL MotorManager/DShot path and check
 * sign conventions, arming gates, remapping, failsafe timing, and BDShot telemetry end-to-end.
 */
class ReferenceRateController
{
public:
    struct Gains
    {
        float kp[3] = {0.030f, 0.030f, 0.200f};
        float ki[3] = {0.300f, 0.300f, 1.000f};
    };

    void Reset() { i_.fill(0.0f); }

    // sp/gyro in rad/s (roll, pitch, yaw), throttle 0..1, dt seconds. out: M1..M4 logical commands 0..1
    void Update(const float sp[3], float throttle, const float gyro[3], float dt, std::array<float, 4>& out)
    {
        float u[3];
        const bool on_ground = (throttle < 0.05f);
        for (int a = 0; a < 3; ++a)
        {
            const float err = sp[a] - gyro[a];
            if (on_ground) { i_[a] = 0.0f; }
            else { i_[a] = std::clamp(i_[a] + g_.ki[a] * err * dt, -0.25f, 0.25f); }
            u[a] = g_.kp[a] * err + i_[a];
        }
        const float r = u[0], p = u[1], y = u[2];
        out[0] = throttle - r - p + y; // M1 rear-right  (CCW)
        out[1] = throttle - r + p - y; // M2 front-right (CW)
        out[2] = throttle + r - p - y; // M3 rear-left   (CW)
        out[3] = throttle + r + p + y; // M4 front-left  (CCW)
        for (auto& m : out) { m = std::clamp(m, 0.0f, 1.0f); }
    }

    Gains& gains() { return g_; }

private:
    Gains g_;
    std::array<float, 3> i_{};
};

} // namespace Sim
