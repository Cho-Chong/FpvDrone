#pragma once

#include <cstddef>
#include <cstdint>

#include "stm32f4xx.h"

#include "Interfaces/ISpiDevice.h"

namespace Drone::Hal::Stm32f4
{

struct Spi3Config
{
    GPIO_TypeDef* sck_port  = GPIOB;
    std::uint8_t  sck_pin   = 3U;
    GPIO_TypeDef* miso_port = GPIOB;
    std::uint8_t  miso_pin  = 4U;
    GPIO_TypeDef* mosi_port = GPIOB;
    std::uint8_t  mosi_pin  = 5U;
    GPIO_TypeDef* cs_port   = GPIOC;
    std::uint8_t  cs_pin    = 1U;
    bool          miso_pull_up = true;
};

/**
 * Bare-metal STM32F4 SPI3 + DMA1 implementation of ISpiDevice.
 *
 * DMA1 Mapping (RM0090 Table 43, Channel 0):
 *   SPI3_RX = DMA1_Stream2 Ch 0 (NVIC Prio 7 -> FreeRTOS-safe TaskNotify)
 *   SPI3_TX = DMA1_Stream7 Ch 0 (avoids USART2_RX SBUS on DMA1_Stream5)
 */
class Spi3Dma final : public ISpiDevice
{
public:
    explicit Spi3Dma(const Spi3Config& config) noexcept;

    void Init() noexcept override;
    void SetSlowClock() noexcept override; // /128 -> 328 kHz @ 42 MHz APB1 (always <= 400 kHz)
    void SetFastClock() noexcept override; // /4   -> 10.5 MHz @ 42 MHz APB1

    void CsLow() noexcept override;
    void CsHigh() noexcept override;

    std::uint8_t TransferByte(std::uint8_t tx) noexcept override;
    bool TransferBlockDma(
        const std::uint8_t* tx_buf,
        std::uint8_t* rx_buf,
        std::size_t len) noexcept override;

    // Called from DMA1_Stream2_IRQHandler
    void HandleRxDmaIrq() noexcept;

private:
    void SetBaudPrescaler(std::uint32_t br_bits) noexcept;

    Spi3Config config_;
    bool initialized_ = false;
    void* waiting_task_ = nullptr; // TaskHandle_t stored opaquely to keep header FreeRTOS-free
};

} // namespace Drone::Hal::Stm32f4
