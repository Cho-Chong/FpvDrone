#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace Drone
{

/**
 * Low-level board- and MCU-agnostic digital ESC output interface (Option A1).
 *
 * - Consumes pre-packed 16-bit DShot frames from MotorManager (non-blocking DMA kick, < 1 us).
 * - Optionally reports decoded mechanical motor RPMs when Bidirectional DShot is enabled.
 */
class IMotorOutput
{
public:
    static constexpr std::size_t kQuadMotorCount = 4U;

    virtual ~IMotorOutput() = default;

    virtual bool Init() noexcept = 0;

    virtual bool IsBidirectional() const noexcept = 0;

    // Non-blocking: kicks off DMA transmission of 16-bit DShot frames for each physical motor
    virtual bool WriteDShotFrames(std::span<const std::uint16_t> frames) noexcept = 0;

    // Optional Bidirectional DShot feedback: copies latest decoded mechanical RPMs (returns false if unavailable)
    virtual bool ReadMotorRpms(std::span<std::uint32_t> rpms_out) noexcept = 0;
};

} // namespace Drone
