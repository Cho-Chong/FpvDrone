#pragma once

#include <cstddef>
#include <cstdint>

#include "stm32f4xx.h"

#include "Interfaces/ISpiDevice.h"

namespace Drone::Hal::Stm32f4
{

struct Spi1Config
{
    GPIO_TypeDef* sck_port     = GPIOA;
    std::uint8_t  sck_pin      = 5U;
    GPIO_TypeDef* miso_port    = GPIOA;
    std::uint8_t  miso_pin     = 6U;
    GPIO_TypeDef* mosi_port    = GPIOA;
    std::uint8_t  mosi_pin     = 7U;
    GPIO_TypeDef* cs_port      = GPIOC;
    std::uint8_t  cs_pin       = 2U;
    bool          miso_pull_up = false;
    bool          mode3        = true; // CPOL=1, CPHA=1 (standard for MPU-6000)
};

/**
 * Bare-metal STM32F4 SPI1 + DMA2 implementation of ISpiDevice for high-rate IMU reads.
 *
 * DMA2 Mapping (RM0090 Table 44, Channel 3 — zero conflicts with ADC1 S0 and TIM8 DShot):
 *   SPI1_RX = DMA2_Stream2 Ch 3 (NVIC Prio 1 — hard real-time, NEVER calls FreeRTOS APIs)
 *   SPI1_TX = DMA2_Stream5 Ch 3
 *
 * Clocks (APB2 = 84 MHz @ 168 MHz SYSCLK):
 *   Slow (config): /128 -> 656 kHz (<= 1 MHz MPU-6000 config spec)
 *   Fast (reads) : /8   -> 10.5 MHz (15-byte burst in 11.4 us; <= 20 MHz sensor read spec)
 */
class Spi1Dma final : public ISpiDevice
{
public:
    explicit Spi1Dma(const Spi1Config& config) noexcept;

    void Init() noexcept override;
    void SetSlowClock() noexcept override;
    void SetFastClock() noexcept override;

    void CsLow() noexcept override;
    void CsHigh() noexcept override;

    std::uint8_t TransferByte(std::uint8_t tx) noexcept override;

    bool TransferBlockDma(
        const std::uint8_t* tx_buf,
        std::uint8_t* rx_buf,
        std::size_t len) noexcept override;

    bool StartTransferDmaAsync(
        const std::uint8_t* tx_buf,
        std::uint8_t* rx_buf,
        std::size_t len,
        DmaCompleteCallback on_complete,
        void* ctx) noexcept override;

    bool IsBusy() const noexcept { return busy_; }

    // Called from DMA2_Stream2_IRQHandler (NVIC Prio 1, bare-metal)
    void HandleRxDmaIrq() noexcept;

private:
    void SetBaudPrescaler(std::uint32_t br_bits) noexcept;
    void ArmDmaStreams(
        const std::uint8_t* tx_buf,
        std::uint8_t* rx_buf,
        std::size_t len,
        bool enable_irq) noexcept;

    Spi1Config          config_;
    bool                initialized_ = false;
    volatile bool       busy_        = false;
    DmaCompleteCallback on_complete_ = nullptr;
    void*               cb_ctx_      = nullptr;
};

} // namespace Drone::Hal::Stm32f4
