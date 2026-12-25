#pragma once

#include <cstdint>

#include "Interfaces/IBarometer.h"
#include "Utility/SeqLock.h"

namespace Drone
{

/**
 * Barometer frontend: owns the backend, ground-reference calibration, altitude + climb-rate
 * filtering, and a lock-free latest-sample slot readable from the 8 kHz control loop.
 *
 * - Update() runs in BaroTask (50 Hz, task context; blocking I2C is fine there).
 * - GetLatest() is wait-free for the writer and safe to call from the bare-metal ISR.
 */
class BaroManager
{
public:
    static constexpr std::uint32_t kGroundRefSamples = 32U; // ~0.64 s average at 50 Hz
    static constexpr std::uint32_t kInvalidAfterFailures = 5U;

    BaroManager() noexcept = default;

    bool Register(IBarometer* baro) noexcept
    {
        if (baro_ != nullptr || baro == nullptr) { return false; }
        baro_ = baro;
        return true;
    }

    bool Init() noexcept;

    // Reads the backend and publishes a new BaroSample. `now_ms` = monotonic ms timestamp.
    void Update(std::uint32_t now_ms) noexcept;

    // Latest published sample (valid flag cleared after repeated read failures)
    bool GetLatest(BaroSample& out) const noexcept { return latest_.Read(out); }

    bool IsPresent() const noexcept { return present_; }

private:
    IBarometer*           baro_    = nullptr;
    bool                  present_ = false;

    // Ground reference (accumulated while stationary at power-up)
    std::uint32_t         ref_count_ = 0U;
    float                 ref_sum_pa_ = 0.0f;
    float                 ref_pa_     = 0.0f;

    // Filters
    float                 alt_lpf_m_  = 0.0f;
    float                 climb_mps_  = 0.0f;
    std::uint32_t         last_ms_    = 0U;
    std::uint32_t         fail_count_ = 0U;

    SeqLock<BaroSample>   latest_;
};

} // namespace Drone
