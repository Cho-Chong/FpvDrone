#include "Control/MotorManager.h"

#include <algorithm>

namespace Drone
{

MotorManager::MotorManager(IMotorOutput& output, float digital_idle_pct) noexcept
    : output_(output)
{
    SetDigitalIdlePct(digital_idle_pct);
}

bool MotorManager::Init() noexcept
{
    armed_.store(false, std::memory_order_relaxed);
    pending_repeats_ = 0U;
    rpms_valid_      = false;
    last_values_11bit_.fill(0U);
    latest_rpms_.fill(0U);
    return output_.Init();
}

void MotorManager::SetDigitalIdlePct(float idle_pct) noexcept
{
    // Clamp idle between 0% and 15% for safety
    digital_idle_pct_ = std::clamp(idle_pct, 0.0f, 0.15f);
}

void MotorManager::SetMotorRemap(const std::array<std::uint8_t, kMotorCount>& logical_to_physical) noexcept
{
    for (std::size_t i = 0U; i < kMotorCount; ++i)
    {
        remap_[i] = static_cast<std::uint8_t>(logical_to_physical[i] % kMotorCount);
    }
}

bool MotorManager::QueueDisarmedCommand(DShotCodec::Command cmd, std::uint8_t repeat_frames) noexcept
{
    if (IsArmed() || repeat_frames == 0U)
    {
        return false;
    }
    pending_cmd_     = cmd;
    pending_repeats_ = repeat_frames;
    return true;
}

void MotorManager::FillTelemetry(drone_MotorTelemetry& out) const noexcept
{
    out = drone_MotorTelemetry_init_zero;
    for (std::size_t i = 0U; i < kMotorCount; ++i)
    {
        out.dshot_value[i] = last_values_11bit_[i];
        out.rpm[i]         = rpms_valid_ ? latest_rpms_[i] : 0U;
    }
    out.rpm_valid     = rpms_valid_;
    out.bidirectional = output_.IsBidirectional();
    out.armed         = IsArmed();
}

void MotorManager::Update(std::span<const float, kMotorCount> logical_throttles) noexcept
{
    // 1. Harvest latest Bidirectional DShot RPMs decoded from the previous frame (if active)
    if (output_.IsBidirectional())
    {
        std::array<std::uint32_t, kMotorCount> phys_rpms{};
        if (output_.ReadMotorRpms(phys_rpms))
        {
            for (std::size_t logical = 0U; logical < kMotorCount; ++logical)
            {
                latest_rpms_[logical] = phys_rpms[remap_[logical]];
            }
            rpms_valid_ = true;
        }
    }

    // 2. Encode 16-bit DShot frames with strict arming gate
    const bool bidir = output_.IsBidirectional();
    const bool armed = IsArmed();
    std::array<std::uint16_t, kMotorCount> phys_frames{};

    if (!armed)
    {
        std::uint16_t cmd_val = 0U;
        bool req_telem        = false;
        if (pending_repeats_ > 0U)
        {
            cmd_val   = static_cast<std::uint16_t>(pending_cmd_);
            req_telem = true; // BLHeli_32 / Bluejay require telemetry bit set on special commands
            --pending_repeats_;
        }

        const std::uint16_t disarmed_frame = DShotCodec::PackFrame(cmd_val, req_telem, bidir);
        phys_frames.fill(disarmed_frame);
        last_values_11bit_.fill(cmd_val);
    }
    else
    {
        pending_repeats_ = 0U;
        for (std::size_t logical = 0U; logical < kMotorCount; ++logical)
        {
            const float raw = std::clamp(logical_throttles[logical], 0.0f, 1.0f);
            const float mapped = digital_idle_pct_ + raw * (1.0f - digital_idle_pct_);
            const std::uint16_t frame = DShotCodec::EncodeThrottle(mapped, true, bidir, false);

            const std::uint8_t phys_idx = remap_[logical];
            phys_frames[phys_idx]       = frame;
            last_values_11bit_[logical] = static_cast<std::uint16_t>((frame >> 5U) & 0x07FFU);
        }
    }

    // 3. Kick off non-blocking DMA output
    (void)output_.WriteDShotFrames(phys_frames);
}

namespace
{
consteval std::uint32_t NrziEncode20(std::uint32_t gcr20)
{
    std::uint32_t raw21 = 0U; // Bit 20 = 0 (falling start bit)
    std::uint32_t prev  = 0U;
    for (int i = 19; i >= 0; --i)
    {
        const std::uint32_t gbit = (gcr20 >> static_cast<unsigned>(i)) & 1U;
        prev  = prev ^ gbit;
        raw21 = (raw21 << 1U) | prev;
    }
    return raw21;
}

static_assert(DShotCodec::PackFrame(0U, false, false) == 0x0000U);
static_assert(DShotCodec::PackFrame(0U, false, true)  == 0x000FU);
static_assert(DShotCodec::EncodeThrottle(1.0f, false, false) == 0x0000U);
static_assert(DShotCodec::EncodeThrottle(1.0f, false, true)  == 0x000FU);
static_assert(((DShotCodec::EncodeThrottle(1.0f, true, false) >> 5U) & 0x07FFU) == 2047U);

consteval bool VerifyGcrStop()
{
    constexpr std::uint32_t gcr_stop = (0x0FU << 15U) | (0x0FU << 10U) | (0x0FU << 5U) | 0x19U; // pkt 0xFFF0
    std::uint32_t rpm = 999U;
    return DShotCodec::DecodeRaw21ToRpm(NrziEncode20(gcr_stop), 14U, rpm) && (rpm == 0U);
}
static_assert(VerifyGcrStop());

consteval bool VerifyGcrSpin()
{
    constexpr std::uint32_t gcr_spin = (0x1DU << 15U) | (0x0FU << 10U) | (0x0AU << 5U) | 0x0EU;
    std::uint32_t rpm = 0U;
    if (!DShotCodec::DecodeRaw21ToRpm(NrziEncode20(gcr_spin), 14U, rpm) || rpm != 8571U)
    {
        return false;
    }
    return !DShotCodec::DecodeRaw21ToRpm(NrziEncode20(gcr_spin) ^ 0x01U, 14U, rpm);
}
static_assert(VerifyGcrSpin());
} // namespace

} // namespace Drone
