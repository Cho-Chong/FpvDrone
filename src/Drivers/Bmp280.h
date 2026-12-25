#pragma once

#include "Drivers/Bmp280Math.h"
#include "Interfaces/IBarometer.h"
#include "Interfaces/II2cBus.h"

namespace Drone
{

/**
 * Bosch BMP280 barometer over I2C (Matek F405-CTR: I2C1 @ 0x76, PB6/PB7).
 * Normal mode, pressure x8 / temp x1, IIR filter 4, 0.5 ms standby (~40 Hz internal rate).
 * Depends only on II2cBus, so it is portable and host-testable with a fake bus.
 */
class Bmp280 final : public IBarometer
{
public:
    static constexpr std::uint8_t kAddrLow  = 0x76U;
    static constexpr std::uint8_t kAddrHigh = 0x77U;

    explicit Bmp280(II2cBus& bus, std::uint8_t addr7 = kAddrLow) noexcept : bus_(bus), addr_(addr7) {}

    bool Init() noexcept override;
    bool Read(BaroRaw& out) noexcept override;
    bool IsHealthy() const noexcept override { return healthy_; }

private:
    bool WriteReg(std::uint8_t reg, std::uint8_t value) noexcept;
    bool ReadRegs(std::uint8_t reg, std::uint8_t* dst, std::size_t len) noexcept;

    II2cBus&           bus_;
    std::uint8_t       addr_;
    Bmp280Math::Calib  calib_{};
    bool               healthy_ = false;
};

} // namespace Drone
