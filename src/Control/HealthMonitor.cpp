#include "Control/HealthMonitor.h"

#include <cmath>

namespace Drone
{

namespace
{
constexpr float kRadToDeg = 57.29577951f;

// cells = floor(v / 4.3) + 1: 4.2->1, 8.4->2, 12.6->3, 16.8->4, 13.2 (4S @ 3.3 V) -> 4
std::uint8_t DetectCells(float vbat_v) noexcept
{
    const int cells = static_cast<int>(vbat_v / 4.3f) + 1;
    return static_cast<std::uint8_t>((cells < 1) ? 1 : (cells > 8) ? 8 : cells);
}
} // namespace

std::uint32_t HealthMonitor::RawFaults(const HealthInputs& in) noexcept
{
    std::uint32_t raw = 0U;

    // --- Control loop & IMU health ---
    if (have_prev_)
    {
        const std::uint32_t dt_ms = in.now_ms - prev_now_ms_;
        if (dt_ms > 0U)
        {
            const std::uint32_t expected = (cfg_.fast_loop_hz / 1000U) * dt_ms;
            const std::uint32_t actual   = in.fast_loop_ticks - prev_ticks_;
            if (actual < (expected / 2U))
            {
                raw |= kFaultFastLoopStall;
            }
        }
        if ((in.imu_miss_count - prev_imu_miss_) > cfg_.imu_miss_per_eval_limit)
        {
            raw |= kFaultImuInvalid;
        }
        if ((in.log_dropped_total - prev_log_drops_) > cfg_.log_drops_per_eval_limit)
        {
            raw |= kFaultLogOverflow;
        }
        if ((in.loop_overrun_count - prev_loop_overruns_) > cfg_.loop_overruns_per_eval_limit)
        {
            raw |= kFaultLoopOverrun;
        }
    }
    if (!in.imu_valid)
    {
        raw |= kFaultImuInvalid;
    }
    if (in.imu_temp_c > cfg_.max_imu_temp_c)
    {
        raw |= kFaultImuOverTemp;
    }

    // --- Power ---
    if (!in.power_valid || in.vbat_v < cfg_.min_pack_v_present)
    {
        raw |= kFaultBatteryAbsent;
    }
    else
    {
        // Lock the cell count while armed so sag during flight cannot re-detect as fewer cells
        if (!in.armed || cells_ == 0U)
        {
            cells_ = DetectCells(in.vbat_v);
        }
        const float per_cell = in.vbat_v / static_cast<float>(cells_);

        if (cells_ > cfg_.max_cells || per_cell > cfg_.cell_overvoltage_v)
        {
            raw |= kFaultBatteryOverV;
        }
        if (per_cell < (in.armed ? cfg_.cell_warn_v : cfg_.cell_arm_min_v))
        {
            raw |= kFaultBatteryLow;
        }
        if (per_cell < cfg_.cell_critical_v)
        {
            raw |= kFaultBatteryCritical;
        }
    }
    if (in.power_valid && in.current_a > cfg_.max_current_a)
    {
        raw |= kFaultOverCurrent;
    }

    // --- Barometer ---
    if (in.baro_present)
    {
        const bool stale = !in.baro_valid || (in.now_ms - in.baro_timestamp_ms) > cfg_.baro_stale_ms;
        if (stale)
        {
            raw |= kFaultBaroStale;
        }
    }
    else if (cfg_.baro_required_for_arm)
    {
        raw |= kFaultBaroStale;
    }

    // --- Logging ---
    if (!in.log_sink_ready)
    {
        raw |= kFaultLogSinkDown;
    }

    // --- Radio ---
    if (cfg_.rx_required && !in.rx_link_ok)
    {
        raw |= kFaultRxLinkLost;
        if (!rx_lost_)
        {
            rx_lost_          = true;
            rx_lost_since_ms_ = in.now_ms;
        }
        if (in.armed && (in.now_ms - rx_lost_since_ms_) >= cfg_.rx_lost_disarm_ms)
        {
            raw |= kFaultRxFailsafe;
        }
    }
    else
    {
        rx_lost_ = false;
    }

    // --- Arm-time posture checks (only while disarmed) ---
    if (!in.armed && in.imu_valid)
    {
        const float gx = in.gyro_rads[0], gy = in.gyro_rads[1], gz = in.gyro_rads[2];
        if (std::sqrt(gx * gx + gy * gy + gz * gz) > cfg_.max_arm_gyro_rads)
        {
            raw |= kFaultImuMotion;
        }

        const float ax = in.accel_mps2[0], ay = in.accel_mps2[1], az = in.accel_mps2[2];
        const float norm = std::sqrt(ax * ax + ay * ay + az * az);
        if (norm > 1.0f)
        {
            // FRD: level => az ~= -g. cos(tilt) = -az / |a|
            float c = -az / norm;
            c = (c > 1.0f) ? 1.0f : (c < -1.0f) ? -1.0f : c;
            if (std::acos(c) * kRadToDeg > cfg_.max_arm_tilt_deg)
            {
                raw |= kFaultTiltTooLarge;
            }
        }
        else
        {
            raw |= kFaultTiltTooLarge; // Implausible accel magnitude (free-fall or dead sensor)
        }
    }

    return raw;
}

HealthResult HealthMonitor::Evaluate(const HealthInputs& in) noexcept
{
    const std::uint32_t raw = RawFaults(in);

    const std::uint32_t before = active_;
    std::uint32_t after        = active_;

    for (std::uint32_t i = 0U; i < kFaultCount; ++i)
    {
        const std::uint32_t bit = 1U << i;
        const bool is_active    = (after & bit) != 0U;
        const bool raw_set      = (raw & bit) != 0U;

        if (raw_set == is_active)
        {
            counters_[i] = 0U; // Condition agrees with latched state: reset opposing counter
            continue;
        }

        const std::uint8_t needed = raw_set ? cfg_.set_after : cfg_.clear_after;
        if (++counters_[i] >= needed)
        {
            counters_[i] = 0U;
            after = raw_set ? (after | bit) : (after & ~bit);
        }
    }

    // In-flight posture faults are suppressed while armed; in-flight, clear them immediately
    if (in.armed)
    {
        after &= ~(kFaultImuMotion | kFaultTiltTooLarge);
    }

    active_ = after;

    have_prev_      = true;
    prev_now_ms_    = in.now_ms;
    prev_ticks_     = in.fast_loop_ticks;
    prev_imu_miss_  = in.imu_miss_count;
    prev_log_drops_ = in.log_dropped_total;
    prev_loop_overruns_ = in.loop_overrun_count;
    ++eval_count_;

    HealthResult r = drone_HealthStatus_init_zero;
    r.active_faults = active_;
    r.newly_set     = active_ & ~before;
    r.newly_cleared = before & ~active_;
    r.cells         = cells_;
    r.arm_allowed   = (eval_count_ >= cfg_.warmup_evals) && ((active_ & cfg_.prevent_arm_mask) == 0U);
    r.force_disarm  = in.armed && ((active_ & cfg_.disarm_mask) != 0U);
    return r;
}

} // namespace Drone
