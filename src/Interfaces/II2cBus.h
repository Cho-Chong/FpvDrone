#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace Drone
{

/**
 * MCU-agnostic blocking I2C master (task context only; never call from the 8 kHz ISR).
 * Used for low-rate sensors (barometer, magnetometer, OLED, etc.).
 */
class II2cBus
{
public:
    virtual ~II2cBus() = default;

    virtual bool Init() noexcept = 0;

    // Write `tx` then (repeated START) read `rx`. Either span may be empty. 7-bit address.
    virtual bool WriteRead(
        std::uint8_t addr7,
        std::span<const std::uint8_t> tx,
        std::span<std::uint8_t> rx) noexcept = 0;
};

} // namespace Drone
