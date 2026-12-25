#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

#include "Drivers/DShotCodec.h"
#include "Interfaces/IMotorOutput.h"
#include "log.pb.h"

namespace Drone
{

/**
 * High-level MotorManager frontend (Option A1):
 * - Enforces a strict hardware Arm/Disarm safety gate (always boots DISARMED, sending DShot 0).
 * - Maps mixer throttle [0.0f, 1.0f] -> [digital_idle_pct, 1.0f] when armed.
 * - Remaps logical mixer motors (0..3) to physical ESC pads (S1..S4) without resoldering wires.
 * - Supports disarmed DShot special commands (lost-model Beep1..5, Turtle Mode reverse spin).
 * - Caches latest Bidirectional DShot motor RPMs for gyro RPM dynamic notch filtering & logging.
 */
class MotorManager
{
public:
    static constexpr std::size_t kMotorCount = IMotorOutput::kQuadMotorCount;

    explicit MotorManager(IMotorOutput& output, float digital_idle_pct = 0.045f) noexcept;

    bool Init() noexcept;

    // Safety arming gate (MUST only be armed after props-off check or valid RC arm switch + zero throttle!)
    // Returns false (and stays disarmed) if arming is currently inhibited by the health monitor.
    bool SetArmed(bool armed) noexcept
    {
        if (armed && arm_inhibit_.load(std::memory_order_acquire))
        {
            armed_.store(false, std::memory_order_release);
            return false;
        }
        armed_.store(armed, std::memory_order_release);
        return true;
    }
    bool IsArmed() const noexcept { return armed_.load(std::memory_order_acquire); }

    // Set by HealthTask: while true, SetArmed(true) is refused. Boots inhibited (fail-safe default).
    void SetArmInhibit(bool inhibit) noexcept { arm_inhibit_.store(inhibit, std::memory_order_release); }
    bool IsArmInhibited() const noexcept { return arm_inhibit_.load(std::memory_order_acquire); }

    void SetDigitalIdlePct(float idle_pct) noexcept;
    void SetMotorRemap(const std::array<std::uint8_t, kMotorCount>& logical_to_physical) noexcept;

    // Queues a disarmed special DShot command (e.g. Beep1..5, SpinDirectionReversed); ignored while armed
    bool QueueDisarmedCommand(DShotCodec::Command cmd, std::uint8_t repeat_frames = 10U) noexcept;

    // Called at 8 kHz from FastLoop / SPI1 DMA complete ISR:
    //   1) Pulls latest Bidirectional DShot RPMs from previous frame (if enabled)
    //   2) Applies arming gate + digital idle + pin remap + DShotCodec framing
    //   3) Kicks off non-blocking DShot600 DMA transfer
    void Update(std::span<const float, kMotorCount> logical_throttles) noexcept;

    const std::array<std::uint16_t, kMotorCount>& LastSentValues() const noexcept { return last_values_11bit_; }
    const std::array<std::uint32_t, kMotorCount>& LatestMotorRpms() const noexcept { return latest_rpms_; }
    bool HasValidRpms() const noexcept { return rpms_valid_; }

    // Fills the Nanopb telemetry message directly (dshot_value, rpm, rpm_valid, bidirectional, armed)
    void FillTelemetry(drone_MotorTelemetry& out) const noexcept;

private:
    IMotorOutput& output_;
    float         digital_idle_pct_ = 0.045f; // 4.5% default digital idle

    std::atomic<bool> armed_{false};
    std::atomic<bool> arm_inhibit_{true};
    std::array<std::uint8_t, kMotorCount>  remap_{0U, 1U, 2U, 3U};
    std::array<std::uint16_t, kMotorCount> last_values_11bit_{0U, 0U, 0U, 0U};
    std::array<std::uint32_t, kMotorCount> latest_rpms_{0U, 0U, 0U, 0U};
    bool rpms_valid_ = false;

    DShotCodec::Command pending_cmd_     = DShotCodec::Command::MotorStop;
    std::uint8_t        pending_repeats_ = 0U;
};

} // namespace Drone
