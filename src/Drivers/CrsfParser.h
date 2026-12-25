#pragma once

#include <array>
#include <cstdint>

#include "Drivers/RcChannelPacking.h"
#include "Interfaces/IRcParser.h"

namespace Drone
{

/**
 * Crossfire / ExpressLRS CRSF: 420 kbaud, 8N1, NOT inverted (digital successor to SBUS).
 *   [sync 0xC8][len][type][payload...][crc8]   len = type + payload + crc, CRC-8 poly 0xD5 over type+payload.
 *   0x16 RC_CHANNELS_PACKED (22-byte payload, same 16 x 11-bit packing as SBUS)
 *   0x14 LINK_STATISTICS    (uplink RSSI/LQ/SNR ...) -> attached to subsequent RC frames
 * CRC-checked and self-synchronizing.
 */
class CrsfParser final : public IRcParser
{
public:
    static constexpr std::size_t  kMaxFrame        = 64U;
    static constexpr std::uint8_t kTypeRcChannels  = 0x16U;
    static constexpr std::uint8_t kTypeLinkStats   = 0x14U;

    constexpr const char* Name() const noexcept override { return "CRSF"; }

    constexpr SerialConfig RequiredSerial() const noexcept override
    {
        return SerialConfig{420000U, false, false, false};
    }

    static constexpr std::uint8_t Crc8(const std::uint8_t* d, std::size_t n) noexcept
    {
        std::uint8_t crc = 0U;
        for (std::size_t i = 0U; i < n; ++i)
        {
            crc ^= d[i];
            for (int b = 0; b < 8; ++b)
            {
                crc = static_cast<std::uint8_t>((crc & 0x80U) ? ((crc << 1U) ^ 0xD5U) : (crc << 1U));
            }
        }
        return crc;
    }

    constexpr bool Feed(std::uint8_t byte, std::uint32_t now_ms, RcFrame& out) noexcept override
    {
        if (count_ >= kMaxFrame)
        {
            count_ = 0U;
        }
        buf_[count_++] = byte;

        bool got = false;
        for (;;)
        {
            // Align to a plausible sync byte (flight-controller address 0xC8, or broadcast 0xEE)
            std::size_t s = 0U;
            while (s < count_ && buf_[s] != 0xC8U && buf_[s] != 0xEEU)
            {
                ++s;
            }
            Drop(s);
            if (count_ < 2U)
            {
                break;
            }

            const std::size_t len = buf_[1];
            if (len < 2U || len > 62U)
            {
                Drop(1U);
                continue;
            }
            const std::size_t total = len + 2U;
            if (count_ < total)
            {
                break;
            }

            if (Crc8(&buf_[2], len - 1U) == buf_[total - 1U])
            {
                got = Handle(len, now_ms, out) || got;
                Drop(total);
            }
            else
            {
                Drop(1U);
            }
        }
        return got;
    }

private:
    constexpr void Drop(std::size_t n) noexcept
    {
        if (n == 0U) { return; }
        const std::size_t remaining = count_ - n;
        for (std::size_t j = 0U; j < remaining; ++j)
        {
            buf_[j] = buf_[n + j];
        }
        count_ = remaining;
    }

    constexpr bool Handle(std::size_t len, std::uint32_t now_ms, RcFrame& out) noexcept
    {
        const std::uint8_t type = buf_[2];
        if (type == kTypeLinkStats && len == 12U)
        {
            has_stats_ = true;
            rssi_dbm_  = static_cast<std::int16_t>(-static_cast<int>(buf_[3])); // payload[0] = -dBm
            lq_        = buf_[5];                                               // payload[2]
            return false;
        }
        if (type == kTypeRcChannels && len == 24U)
        {
            std::array<std::uint16_t, kRcChannelCount> raw{};
            RcPacking::Unpack11x16(&buf_[3], raw);

            out = RcFrame{};
            for (std::size_t i = 0U; i < kRcChannelCount; ++i)
            {
                out.channels_us[i] = RcPacking::TicksToUs(raw[i]);
            }
            out.has_link_stats = has_stats_;
            out.link_quality   = lq_;
            out.rssi_dbm       = rssi_dbm_;
            out.timestamp_ms   = now_ms;
            return true;
        }
        return false;
    }

    std::array<std::uint8_t, kMaxFrame> buf_{};
    std::size_t                         count_     = 0U;
    bool                                has_stats_ = false;
    std::uint8_t                        lq_        = 0U;
    std::int16_t                        rssi_dbm_  = 0;
};

} // namespace Drone
