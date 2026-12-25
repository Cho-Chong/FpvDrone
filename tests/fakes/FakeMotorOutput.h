#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>

#include "Interfaces/IMotorOutput.h"

namespace Fakes
{

/**
 * Fake ESC output: records the 16-bit DShot frames MotorManager sends, validates their CRC,
 * and (optionally) plays the ESC side of Bidirectional DShot by returning RPM from a callback.
 */
class FakeMotorOutput final : public Drone::IMotorOutput
{
public:
    explicit FakeMotorOutput(bool bidirectional = false) : bidirectional_(bidirectional) {}

    bool Init() noexcept override { ++init_calls; return init_ok; }
    bool IsBidirectional() const noexcept override { return bidirectional_; }

    bool WriteDShotFrames(std::span<const std::uint16_t> frames) noexcept override
    {
        if (reject_writes || frames.size() < kQuadMotorCount) { ++rejected; return false; }
        for (std::size_t i = 0; i < kQuadMotorCount; ++i)
        {
            const std::uint16_t f = frames[i];
            const std::uint16_t val12 = static_cast<std::uint16_t>(f >> 4);
            std::uint16_t crc = (val12 ^ (val12 >> 4) ^ (val12 >> 8)) & 0xF;
            if (bidirectional_) { crc = (~crc) & 0xF; }
            if (crc != (f & 0xF)) { ++crc_errors; }
            last_frames[i] = f;
        }
        ++frames_written;
        return true;
    }

    bool ReadMotorRpms(std::span<std::uint32_t> rpms_out) noexcept override
    {
        if (!bidirectional_ || !rpm_provider || rpms_out.size() < kQuadMotorCount) { return false; }
        std::array<std::uint32_t, kQuadMotorCount> r{};
        if (!rpm_provider(r)) { return false; }
        for (std::size_t i = 0; i < kQuadMotorCount; ++i) { rpms_out[i] = r[i]; }
        return true;
    }

    // Decoded 11-bit DShot value (0 = stop, 1..47 = command, 48..2047 = throttle)
    std::uint16_t Value(std::size_t i) const { return (last_frames[i] >> 5) & 0x7FF; }
    bool Telemetry(std::size_t i) const { return ((last_frames[i] >> 4) & 1U) != 0; }

    // Normalized motor command the ESC would apply: 0 for stop/commands, else (v-48)/1999
    double Throttle(std::size_t i) const
    {
        const std::uint16_t v = Value(i);
        return (v < 48U) ? 0.0 : static_cast<double>(v - 48U) / 1999.0;
    }

    std::array<std::uint16_t, kQuadMotorCount> last_frames{};
    std::function<bool(std::array<std::uint32_t, kQuadMotorCount>&)> rpm_provider;
    bool          init_ok        = true;
    bool          reject_writes  = false;
    int           init_calls     = 0;
    int           frames_written = 0;
    int           rejected       = 0;
    int           crc_errors     = 0;

private:
    bool bidirectional_;
};

} // namespace Fakes
