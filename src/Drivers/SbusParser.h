#pragma once

#include <array>
#include <cstdint>

#include "Drivers/RcChannelPacking.h"
#include "Interfaces/IRcParser.h"

namespace Drone
{

/**
 * Classic (analog-inverted) Futaba SBUS: 100 kbaud, 8E2, inverted polarity, 25-byte frames.
 *   [0x0F][22 bytes: 16 x 11-bit ch][flags][end]   flags: b2 = frame lost, b3 = failsafe
 *   end byte = 0x00 (or 0x04/0x14/0x24/0x34 for SBUS2 telemetry slots).
 * Self-synchronizing sliding window (no timing dependence).
 */
class SbusParser final : public IRcParser
{
public:
    static constexpr std::size_t kFrameSize = 25U;

    constexpr const char* Name() const noexcept override { return "SBUS"; }

    constexpr SerialConfig RequiredSerial() const noexcept override
    {
        return SerialConfig{100000U, true, true, true};
    }

    constexpr bool Feed(std::uint8_t byte, std::uint32_t now_ms, RcFrame& out) noexcept override
    {
        if (count_ == 0U && byte != 0x0FU)
        {
            return false;
        }
        buf_[count_++] = byte;
        if (count_ < kFrameSize)
        {
            return false;
        }

        const std::uint8_t end = buf_[24];
        if (end == 0x00U || (end & 0x0FU) == 0x04U)
        {
            std::array<std::uint16_t, kRcChannelCount> raw{};
            RcPacking::Unpack11x16(&buf_[1], raw);

            out = RcFrame{};
            for (std::size_t i = 0U; i < kRcChannelCount; ++i)
            {
                out.channels_us[i] = RcPacking::TicksToUs(raw[i]);
            }
            const std::uint8_t flags = buf_[23];
            out.frame_lost   = (flags & 0x04U) != 0U;
            out.failsafe     = (flags & 0x08U) != 0U;
            out.timestamp_ms = now_ms;
            count_           = 0U;
            return true;
        }

        // Bad end byte: slide the window to the next candidate start byte
        std::size_t i = 1U;
        while (i < kFrameSize && buf_[i] != 0x0FU)
        {
            ++i;
        }
        const std::size_t remaining = kFrameSize - i;
        for (std::size_t j = 0U; j < remaining; ++j)
        {
            buf_[j] = buf_[i + j];
        }
        count_ = remaining;
        return false;
    }

private:
    std::array<std::uint8_t, kFrameSize> buf_{};
    std::size_t                          count_ = 0U;
};

} // namespace Drone
