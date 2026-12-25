#include "Hal/Stm32f4/GpioLed.h"

namespace Drone::Hal::Stm32f4
{

namespace
{
void EnableGpioClock(const GPIO_TypeDef* port) noexcept
{
    if (port == GPIOA)      { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; }
    else if (port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; }
    else if (port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; }
    else if (port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; }
    else if (port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; }
}
} // namespace

GpioLed::GpioLed(GPIO_TypeDef* port, std::uint8_t pin, bool active_high) noexcept
    : port_(port)
    , pin_(pin)
    , active_high_(active_high)
{
}

void GpioLed::Init() noexcept
{
    EnableGpioClock(port_);
    (void)RCC->AHB1ENR;

    Set(false);
    const std::uint32_t shift2 = static_cast<std::uint32_t>(pin_) * 2U;
    port_->MODER = (port_->MODER & ~(0x3U << shift2)) | (0x1U << shift2); // Push-pull output
    port_->OTYPER &= ~(1U << pin_);
}

void GpioLed::Set(bool on) noexcept
{
    const bool drive_high = active_high_ ? on : !on;
    port_->BSRR = drive_high ? (1U << pin_) : (1U << (pin_ + 16U));
}

} // namespace Drone::Hal::Stm32f4
