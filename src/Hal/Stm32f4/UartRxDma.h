#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "stm32f4xx.h"

#include "Interfaces/IRxByteSource.h"

namespace Drone::Hal::Stm32f4
{

/**
 * Receive-only UART pad description. Any of USART1/2/3/6 works as long as the chosen DMA
 * stream/channel is free (see RM0090 Table 43). Matek F405-CTR SBUS pad:
 * USART2_RX = PA3 (AF7) -> DMA1_Stream5 Channel 4.
 */
struct UartRxConfig
{
    USART_TypeDef*       usart;
    GPIO_TypeDef*        rx_port;
    std::uint8_t         rx_pin;
    std::uint8_t         rx_af;          // 7 for USART1..3, 8 for USART6/UART4/5
    DMA_TypeDef*         dma;
    DMA_Stream_TypeDef*  stream;
    std::uint8_t         stream_index;   // 0..7
    std::uint8_t         dma_channel;    // 0..7
    bool                 hw_inverted_pad; // Board has a hardware signal inverter on this pad (classic SBUS)
};

/**
 * Circular-DMA UART receiver: zero interrupts, zero CPU per byte. The 256-byte ring is drained
 * by polling the DMA write position from RcTask (500 Hz => >=84 bytes of headroom even at 420 kbaud).
 */
class UartRxDma final : public IRxByteSource
{
public:
    static constexpr std::size_t kRingSize = 256U;

    explicit UartRxDma(const UartRxConfig& config) noexcept : config_(config) {}

    bool SupportsPolarity(bool inverted) const noexcept override { return inverted == config_.hw_inverted_pad; }
    bool Init(const SerialConfig& cfg) noexcept override;
    std::size_t Read(std::span<std::uint8_t> dst) noexcept override;

private:
    UartRxConfig config_;
    bool         initialized_ = false;
    std::size_t  read_idx_    = 0U;
    alignas(4) std::array<std::uint8_t, kRingSize> ring_{};
};

} // namespace Drone::Hal::Stm32f4
