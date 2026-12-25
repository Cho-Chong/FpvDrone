#include "Sensors/BaroManager.h"

#include "Sensors/BaroMath.h"

namespace Drone
{

namespace
{
constexpr float kAltLpfAlpha   = 0.25f; // ~50 Hz -> ~ 0.06 s time constant on altitude
constexpr float kClimbLpfAlpha = 0.10f; // heavier smoothing on the derivative
} // namespace

bool BaroManager::Init() noexcept
{
    if (baro_ == nullptr)
    {
        return false;
    }
    present_    = baro_->Init();
    ref_count_  = 0U;
    ref_sum_pa_ = 0.0f;
    ref_pa_     = 0.0f;
    fail_count_ = 0U;
    return present_;
}

void BaroManager::Update(std::uint32_t now_ms) noexcept
{
    if (!present_ || baro_ == nullptr)
    {
        return;
    }

    BaroRaw raw{};
    if (!baro_->Read(raw))
    {
        if (++fail_count_ >= kInvalidAfterFailures)
        {
            BaroSample bad = drone_BaroSample_init_zero;
            bad.timestamp_ms = now_ms;
            bad.valid        = false;
            latest_.Write(bad);
        }
        return;
    }
    fail_count_ = 0U;

    // Phase 1: average the first N samples to establish the power-up ground reference
    if (ref_count_ < kGroundRefSamples)
    {
        ref_sum_pa_ += raw.pressure_pa;
        ++ref_count_;
        if (ref_count_ == kGroundRefSamples)
        {
            ref_pa_     = ref_sum_pa_ / static_cast<float>(kGroundRefSamples);
            alt_lpf_m_  = 0.0f;
            climb_mps_  = 0.0f;
            last_ms_    = now_ms;
        }
        return; // Not published until the reference is valid
    }

    // Phase 2: altitude + climb-rate
    const float alt_m = BaroMath::PressureToAltitudeM(raw.pressure_pa, ref_pa_);
    const float dt_s  = static_cast<float>(now_ms - last_ms_) * 0.001f;
    last_ms_          = now_ms;

    const float prev_alt = alt_lpf_m_;
    alt_lpf_m_ += kAltLpfAlpha * (alt_m - alt_lpf_m_);
    if (dt_s > 0.0005f)
    {
        const float vz = (alt_lpf_m_ - prev_alt) / dt_s;
        climb_mps_ += kClimbLpfAlpha * (vz - climb_mps_);
    }

    BaroSample s = drone_BaroSample_init_zero;
    s.pressure_pa    = raw.pressure_pa;
    s.temp_c         = raw.temp_c;
    s.altitude_m     = alt_lpf_m_;
    s.climb_rate_mps = climb_mps_;
    s.timestamp_ms   = now_ms;
    s.valid          = true;
    latest_.Write(s);
}

} // namespace Drone
