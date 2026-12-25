#include "Hal/Stm32f4/I2c1.h"

namespace Drone::Hal::Stm32f4
{

namespace
{
constexpr std::uint32_t kSpinLimit = 20000U; // ~ >1 ms worst-case at 168 MHz per wait

void EnableGpioClock(const GPIO_TypeDef* port) noexcept
{
    if (port == GPIOA)      { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; }
    else if (port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; }
    else if (port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; }
    else if (port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; }
    else if (port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; }
}

void SetPinMode(GPIO_TypeDef* port, std::uint8_t pin, std::uint32_t mode) noexcept
{
    const std::uint32_t s = static_cast<std::uint32_t>(pin) * 2U;
    port->MODER = (port->MODER & ~(0x3U << s)) | (mode << s);
}

void ConfigOpenDrainPin(GPIO_TypeDef* port, std::uint8_t pin, std::uint32_t mode, std::uint32_t af) noexcept
{
    const std::uint32_t s = static_cast<std::uint32_t>(pin) * 2U;
    port->OTYPER  |= (1U << pin);                                   // Open-drain
    port->OSPEEDR  = (port->OSPEEDR & ~(0x3U << s)) | (0x2U << s);
    port->PUPDR    = (port->PUPDR   & ~(0x3U << s)) | (0x1U << s);  // Weak internal pull-up (external pull-ups on board)
    const std::uint32_t idx = pin / 8U;
    const std::uint32_t sh  = (static_cast<std::uint32_t>(pin) % 8U) * 4U;
    port->AFR[idx] = (port->AFR[idx] & ~(0xFU << sh)) | (af << sh);
    SetPinMode(port, pin, mode);
}

void SpinDelay() noexcept
{
    for (std::uint32_t i = 0U; i < 400U; i = i + 1U)
    {
        asm volatile("nop"); // ~ a few us (bit-bang SCL during recovery)
    }
}
} // namespace

bool I2c1::WaitFlag(volatile std::uint32_t& reg, std::uint32_t mask, bool set) noexcept
{
    for (std::uint32_t i = 0U; i < kSpinLimit; ++i)
    {
        const bool is_set = (reg & mask) != 0U;
        if (is_set == set)
        {
            return true;
        }
        if ((I2C1->SR1 & (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO)) != 0U)
        {
            return false;
        }
    }
    return false;
}

void I2c1::ConfigPins() noexcept
{
    EnableGpioClock(config_.scl_port);
    EnableGpioClock(config_.sda_port);
    ConfigOpenDrainPin(config_.scl_port, config_.scl_pin, 0x2U, 4U); // AF4 = I2C1
    ConfigOpenDrainPin(config_.sda_port, config_.sda_pin, 0x2U, 4U);
}

void I2c1::ConfigPeripheral() noexcept
{
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;

    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0U;

    // APB1 = 42 MHz, 400 kHz fast mode, duty 2:1: CCR = 42 MHz / (3 * 400 kHz) = 35, TRISE = 300 ns * 42 MHz + 1 = 13
    I2C1->CR2   = 42U;
    I2C1->CCR   = I2C_CCR_FS | 35U;
    I2C1->TRISE = 13U;
    I2C1->CR1   = I2C_CR1_PE;
}

void I2c1::RecoverBus() noexcept
{
    // Release a slave holding SDA low mid-byte: manually clock SCL up to 9 times, then issue STOP
    I2C1->CR1 &= ~I2C_CR1_PE;
    SetPinMode(config_.scl_port, config_.scl_pin, 0x1U); // GPIO output (open-drain)
    SetPinMode(config_.sda_port, config_.sda_pin, 0x1U);
    config_.sda_port->BSRR = (1U << config_.sda_pin);

    for (int i = 0; i < 9; ++i)
    {
        if ((config_.sda_port->IDR & (1U << config_.sda_pin)) != 0U)
        {
            break;
        }
        config_.scl_port->BSRR = (1U << (config_.scl_pin + 16U));
        SpinDelay();
        config_.scl_port->BSRR = (1U << config_.scl_pin);
        SpinDelay();
    }

    // STOP: SDA low -> SCL high -> SDA high
    config_.sda_port->BSRR = (1U << (config_.sda_pin + 16U));
    SpinDelay();
    config_.scl_port->BSRR = (1U << config_.scl_pin);
    SpinDelay();
    config_.sda_port->BSRR = (1U << config_.sda_pin);
    SpinDelay();

    SetPinMode(config_.scl_port, config_.scl_pin, 0x2U);
    SetPinMode(config_.sda_port, config_.sda_pin, 0x2U);
    ConfigPeripheral();
}

bool I2c1::Init() noexcept
{
    if (initialized_)
    {
        return true;
    }
    ConfigPins();
    RecoverBus(); // Also leaves peripheral configured and enabled
    initialized_ = true;
    return true;
}

bool I2c1::Fail() noexcept
{
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1->SR1 = 0U; // Clear AF / BERR / ARLO
    I2C1->CR1 &= ~(I2C_CR1_POS | I2C_CR1_ACK);
    if ((I2C1->SR2 & I2C_SR2_BUSY) != 0U)
    {
        RecoverBus();
    }
    return false;
}

bool I2c1::WriteRead(
    std::uint8_t addr7,
    std::span<const std::uint8_t> tx,
    std::span<std::uint8_t> rx) noexcept
{
    if (!initialized_ || (tx.empty() && rx.empty()))
    {
        return false;
    }

    if (!WaitFlag(I2C1->SR2, I2C_SR2_BUSY, false))
    {
        RecoverBus();
        if ((I2C1->SR2 & I2C_SR2_BUSY) != 0U)
        {
            return false;
        }
    }

    // ---- Write phase ----
    if (!tx.empty())
    {
        I2C1->CR1 |= I2C_CR1_START;
        if (!WaitFlag(I2C1->SR1, I2C_SR1_SB, true)) { return Fail(); }
        I2C1->DR = static_cast<std::uint32_t>(addr7 << 1U);
        if (!WaitFlag(I2C1->SR1, I2C_SR1_ADDR, true)) { return Fail(); }
        (void)I2C1->SR2; // Clear ADDR

        for (const std::uint8_t b : tx)
        {
            if (!WaitFlag(I2C1->SR1, I2C_SR1_TXE, true)) { return Fail(); }
            I2C1->DR = b;
        }
        if (!WaitFlag(I2C1->SR1, I2C_SR1_BTF, true)) { return Fail(); }

        if (rx.empty())
        {
            I2C1->CR1 |= I2C_CR1_STOP;
            return true;
        }
    }

    // ---- Read phase (repeated START) ----
    const std::size_t n = rx.size();
    I2C1->CR1 |= I2C_CR1_ACK;
    if (n == 2U)
    {
        I2C1->CR1 |= I2C_CR1_POS;
    }
    I2C1->CR1 |= I2C_CR1_START;
    if (!WaitFlag(I2C1->SR1, I2C_SR1_SB, true)) { return Fail(); }
    I2C1->DR = static_cast<std::uint32_t>((addr7 << 1U) | 1U);
    if (!WaitFlag(I2C1->SR1, I2C_SR1_ADDR, true)) { return Fail(); }

    if (n == 1U)
    {
        I2C1->CR1 &= ~I2C_CR1_ACK;
        (void)I2C1->SR2; // Clear ADDR
        I2C1->CR1 |= I2C_CR1_STOP;
        if (!WaitFlag(I2C1->SR1, I2C_SR1_RXNE, true)) { return Fail(); }
        rx[0] = static_cast<std::uint8_t>(I2C1->DR);
    }
    else if (n == 2U)
    {
        (void)I2C1->SR2; // Clear ADDR
        I2C1->CR1 &= ~I2C_CR1_ACK;
        if (!WaitFlag(I2C1->SR1, I2C_SR1_BTF, true)) { return Fail(); }
        I2C1->CR1 |= I2C_CR1_STOP;
        rx[0] = static_cast<std::uint8_t>(I2C1->DR);
        rx[1] = static_cast<std::uint8_t>(I2C1->DR);
        I2C1->CR1 &= ~I2C_CR1_POS;
    }
    else
    {
        (void)I2C1->SR2; // Clear ADDR
        std::size_t i = 0U;
        while ((n - i) > 3U)
        {
            if (!WaitFlag(I2C1->SR1, I2C_SR1_RXNE, true)) { return Fail(); }
            rx[i++] = static_cast<std::uint8_t>(I2C1->DR);
        }
        // Last 3 bytes: DataN-2 in DR, DataN-1 in shift register, SCL held low once BTF sets
        if (!WaitFlag(I2C1->SR1, I2C_SR1_BTF, true)) { return Fail(); }
        I2C1->CR1 &= ~I2C_CR1_ACK;
        rx[i++] = static_cast<std::uint8_t>(I2C1->DR);
        if (!WaitFlag(I2C1->SR1, I2C_SR1_BTF, true)) { return Fail(); }
        I2C1->CR1 |= I2C_CR1_STOP;
        rx[i++] = static_cast<std::uint8_t>(I2C1->DR);
        rx[i++] = static_cast<std::uint8_t>(I2C1->DR);
    }

    I2C1->CR1 |= I2C_CR1_ACK; // Re-arm ACK for next transfer
    return true;
}

} // namespace Drone::Hal::Stm32f4
