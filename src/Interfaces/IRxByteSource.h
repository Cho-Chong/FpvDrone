#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace Drone
{

/** Serial line settings requested by an RC protocol. */
struct SerialConfig
{
    std::uint32_t baud         = 115200U;
    bool          even_parity  = false;
    bool          two_stop_bits = false;
    bool          inverted     = false; // Wire polarity is inverted vs. idle-high UART (classic SBUS)
};

/**
 * MCU-agnostic non-blocking serial receive source (DMA ring on STM32F4).
 * The board decides which UART pad feeds the receiver and whether it has a hardware inverter.
 */
class IRxByteSource
{
public:
    virtual ~IRxByteSource() = default;

    // True if this pad can deliver the requested wire polarity (inverted pad vs. normal pad)
    virtual bool SupportsPolarity(bool inverted) const noexcept = 0;

    virtual bool Init(const SerialConfig& cfg) noexcept = 0;

    // Copies up to dst.size() pending bytes; returns count (0 if none). Never blocks.
    virtual std::size_t Read(std::span<std::uint8_t> dst) noexcept = 0;
};

} // namespace Drone
