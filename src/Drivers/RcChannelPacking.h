#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "Interfaces/IRcParser.h"

namespace Drone::RcPacking
{

// SBUS and CRSF both pack 16 channels x 11 bits, LSB-first, into 22 bytes
constexpr void Unpack11x16(const std::uint8_t* p, std::array<std::uint16_t, kRcChannelCount>& raw) noexcept
{
    std::uint32_t acc  = 0U;
    unsigned      bits = 0U;
    std::size_t   idx  = 0U;
    for (std::size_t i = 0U; i < 22U; ++i)
    {
        acc |= static_cast<std::uint32_t>(p[i]) << bits;
        bits += 8U;
        while (bits >= 11U && idx < kRcChannelCount)
        {
            raw[idx++] = static_cast<std::uint16_t>(acc & 0x7FFU);
            acc >>= 11U;
            bits -= 11U;
        }
    }
}

constexpr void Pack11x16(const std::array<std::uint16_t, kRcChannelCount>& raw, std::uint8_t* p) noexcept
{
    std::uint32_t acc  = 0U;
    unsigned      bits = 0U;
    std::size_t   out  = 0U;
    for (std::size_t i = 0U; i < kRcChannelCount; ++i)
    {
        acc |= static_cast<std::uint32_t>(raw[i] & 0x7FFU) << bits;
        bits += 11U;
        while (bits >= 8U)
        {
            p[out++] = static_cast<std::uint8_t>(acc & 0xFFU);
            acc >>= 8U;
            bits -= 8U;
        }
    }
}

// Nominal 172..1811 ticks (988..2011 us), 992 = 1500 us (same mapping for SBUS and CRSF)
constexpr std::uint16_t TicksToUs(std::uint16_t ticks) noexcept
{
    const std::int32_t us = 1500 + (5 * (static_cast<std::int32_t>(ticks) - 992)) / 8;
    return static_cast<std::uint16_t>((us < 800) ? 800 : (us > 2200) ? 2200 : us);
}

constexpr std::uint16_t UsToTicks(std::uint16_t us) noexcept
{
    return static_cast<std::uint16_t>(992 + (8 * (static_cast<std::int32_t>(us) - 1500)) / 5);
}

} // namespace Drone::RcPacking
