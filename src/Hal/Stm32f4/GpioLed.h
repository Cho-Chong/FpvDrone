#pragma once

#include <cstdint>

#include "stm32f4xx.h"

#include "Interfaces/ILed.h"

namespace Drone::Hal::Stm32f4
{

class GpioLed final : public ILed
{
public:
    GpioLed(GPIO_TypeDef* port, std::uint8_t pin, bool active_high = true) noexcept;

    void Init() noexcept override;
    void Set(bool on) noexcept override;

private:
    GPIO_TypeDef* port_;
    std::uint8_t  pin_;
    bool          active_high_;
};

} // namespace Drone::Hal::Stm32f4
