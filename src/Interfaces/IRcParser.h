#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "Interfaces/IRxByteSource.h"
#include "log.pb.h"

namespace Drone
{

constexpr std::size_t kRcChannelCount = 16U;

/**
 * Protocol-independent RC frame: channels in microseconds (1000..2000, 1500 = center).
 * Reuses the Nanopb-generated drone_RcSample directly (logged without conversion).
 */
using RcFrame = drone_RcSample;

/**
 * Byte-stream RC protocol decoder (SBUS, CRSF, iBUS, F.Port...). Pure logic: no hardware, no RTOS.
 * Feed() is called for every received byte and returns true when a complete, validated RC frame
 * has been written to `out`.
 */
class IRcParser
{
public:
    constexpr virtual ~IRcParser() = default;

    constexpr virtual const char* Name() const noexcept = 0;
    constexpr virtual SerialConfig RequiredSerial() const noexcept = 0;
    constexpr virtual bool Feed(std::uint8_t byte, std::uint32_t now_ms, RcFrame& out) noexcept = 0;
};

} // namespace Drone
