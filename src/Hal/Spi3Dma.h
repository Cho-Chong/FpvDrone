#pragma once

#include <cstddef>
#include <cstdint>

namespace Drone
{

/**
 * Bare-metal STM32F405 SPI3 + DMA1 driver for the Matek F405-CTR MicroSD slot.
 *
 * Pinout (verified against MATEKF405CTR/config.h & DS8626 Table 9):
 *   PB3 = SPI3_SCK  (AF6)
 *   PB4 = SPI3_MISO (AF6, internal pull-up)
 *   PB5 = SPI3_MOSI (AF6)
 *   PC1 = SDCARD_CS (GPIO Push-Pull Output, active low)
 *
 * DMA1 Mapping (RM0090 Table 43, Channel 0):
 *   SPI3_RX = DMA1_Stream2 Ch 0 (NVIC Prio 7 -> FreeRTOS-safe TaskNotify)
 *   SPI3_TX = DMA1_Stream7 Ch 0 (avoids USART2_RX SBUS on DMA1_Stream5)
 */
class Spi3Dma
{
public:
    static Spi3Dma& Instance() noexcept;

    void Init() noexcept;
    void SetSlowClock() noexcept; // <= 400 kHz for SD card initialization
    void SetFastClock() noexcept; // 4 MHz @ 16 MHz APB1 / 10.5 MHz @ 42 MHz APB1

    void CsLow() noexcept;
    void CsHigh() noexcept;

    std::uint8_t TransferByte(std::uint8_t tx) noexcept;

    // 512-byte (or arbitrary) DMA transfers; sleeps LogTask via FreeRTOS TaskNotify while active
    bool ReadBlockDma(std::uint8_t* dst, std::size_t len) noexcept;
    bool WriteBlockDma(const std::uint8_t* src, std::size_t len) noexcept;

    // Called from DMA1_Stream2_IRQHandler
    void HandleRxDmaIrq() noexcept;

private:
    Spi3Dma() = default;

    bool RunDmaTransfer(const std::uint8_t* tx_buf, std::uint8_t* rx_buf, std::size_t len) noexcept;
    void SetBaudPrescaler(std::uint32_t br_bits) noexcept;

    bool initialized_ = false;
    void* waiting_task_ = nullptr; // TaskHandle_t stored opaquely to keep header FreeRTOS-free
};

} // namespace Drone
