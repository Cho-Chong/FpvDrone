#pragma once

#include <cstdint>

#include "stm32f4xx.h"

#include "Interfaces/II2cBus.h"

namespace Drone::Hal::Stm32f4
{

struct I2c1Config
{
    GPIO_TypeDef* scl_port;
    std::uint8_t  scl_pin;
    GPIO_TypeDef* sda_port;
    std::uint8_t  sda_pin;
};

/**
 * Polled I2C1 master (AF4, open-drain, 400 kHz fast mode @ APB1 = 42 MHz).
 * All waits are bounded; on a hung bus it toggles SCL to release SDA and resets the peripheral.
 * Task context only (typical 6-byte BMP280 burst ~ 0.25 ms).
 */
class I2c1 final : public II2cBus
{
public:
    explicit I2c1(const I2c1Config& config) noexcept : config_(config) {}

    bool Init() noexcept override;
    bool WriteRead(
        std::uint8_t addr7,
        std::span<const std::uint8_t> tx,
        std::span<std::uint8_t> rx) noexcept override;

private:
    void ConfigPins() noexcept;
    void ConfigPeripheral() noexcept;
    void RecoverBus() noexcept;
    bool WaitFlag(volatile std::uint32_t& reg, std::uint32_t mask, bool set) noexcept;
    bool Fail() noexcept;

    I2c1Config config_;
    bool       initialized_ = false;
};

} // namespace Drone::Hal::Stm32f4
