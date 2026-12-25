#include "Hal/Stm32f4/UartRxDma.h"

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

// Returns the USART's peripheral clock in Hz, or 0 for an unsupported instance
std::uint32_t EnableUsartClock(const USART_TypeDef* u) noexcept
{
    const std::uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    const std::uint32_t ppre2 = (RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;
    const std::uint32_t pclk1 = (ppre1 < 4U) ? SystemCoreClock : (SystemCoreClock >> (ppre1 - 3U));
    const std::uint32_t pclk2 = (ppre2 < 4U) ? SystemCoreClock : (SystemCoreClock >> (ppre2 - 3U));

    if (u == USART1)      { RCC->APB2ENR |= RCC_APB2ENR_USART1EN; return pclk2; }
    else if (u == USART6) { RCC->APB2ENR |= RCC_APB2ENR_USART6EN; return pclk2; }
    else if (u == USART2) { RCC->APB1ENR |= RCC_APB1ENR_USART2EN; return pclk1; }
    else if (u == USART3) { RCC->APB1ENR |= RCC_APB1ENR_USART3EN; return pclk1; }
    return 0U;
}

void ClearDmaStreamFlags(DMA_TypeDef* dma, std::uint8_t idx) noexcept
{
    constexpr std::uint32_t kShift[4] = {0U, 6U, 16U, 22U};
    const std::uint32_t flags = 0x3DU << kShift[idx % 4U]; // TCIF | HTIF | TEIF | DMEIF | FEIF
    if (idx < 4U) { dma->LIFCR = flags; } else { dma->HIFCR = flags; }
}
} // namespace

bool UartRxDma::Init(const SerialConfig& cfg) noexcept
{
    if (initialized_ || cfg.baud == 0U || config_.stream_index > 7U)
    {
        return initialized_;
    }

    // 1. Clocks
    EnableGpioClock(config_.rx_port);
    if (config_.dma == DMA1) { RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN; } else { RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN; }
    const std::uint32_t pclk = EnableUsartClock(config_.usart);
    (void)RCC->APB1ENR;
    if (pclk == 0U)
    {
        return false;
    }

    // 2. RX pin: alternate function, pull-up (UART idles high; keeps pad quiet when RX unplugged)
    const std::uint32_t s2 = static_cast<std::uint32_t>(config_.rx_pin) * 2U;
    config_.rx_port->MODER   = (config_.rx_port->MODER   & ~(0x3U << s2)) | (0x2U << s2);
    config_.rx_port->OSPEEDR = (config_.rx_port->OSPEEDR & ~(0x3U << s2)) | (0x2U << s2);
    config_.rx_port->PUPDR   = (config_.rx_port->PUPDR   & ~(0x3U << s2)) | (0x1U << s2);
    const std::uint32_t afr_idx = config_.rx_pin / 8U;
    const std::uint32_t afr_sh  = (static_cast<std::uint32_t>(config_.rx_pin) % 8U) * 4U;
    config_.rx_port->AFR[afr_idx] = (config_.rx_port->AFR[afr_idx] & ~(0xFU << afr_sh)) | (static_cast<std::uint32_t>(config_.rx_af) << afr_sh);

    // 3. USART: oversampling x16, BRR = round(pclk / baud) (mantissa:frac packed), RX + DMA only
    USART_TypeDef* const u = config_.usart;
    u->CR1 = 0U;
    u->BRR = (pclk + (cfg.baud / 2U)) / cfg.baud;
    u->CR2 = cfg.two_stop_bits ? (0x2U << USART_CR2_STOP_Pos) : 0U;
    u->CR3 = USART_CR3_DMAR;
    std::uint32_t cr1 = USART_CR1_RE;
    if (cfg.even_parity)
    {
        cr1 |= USART_CR1_PCE | USART_CR1_M; // 8 data + even parity = 9-bit frame (parity stripped from DR)
    }
    u->CR1 = cr1 | USART_CR1_UE;

    // 4. Circular DMA: USARTx->DR -> ring_ (peripheral-to-memory, byte-wide)
    config_.stream->CR &= ~DMA_SxCR_EN;
    while ((config_.stream->CR & DMA_SxCR_EN) != 0U)
    {
    }
    ClearDmaStreamFlags(config_.dma, config_.stream_index);
    config_.stream->PAR  = reinterpret_cast<std::uintptr_t>(&u->DR);
    config_.stream->M0AR = reinterpret_cast<std::uintptr_t>(ring_.data());
    config_.stream->NDTR = static_cast<std::uint32_t>(kRingSize);
    config_.stream->FCR  = 0U;
    config_.stream->CR   = (static_cast<std::uint32_t>(config_.dma_channel) << DMA_SxCR_CHSEL_Pos)
                         | DMA_SxCR_PL_0 | DMA_SxCR_MINC | DMA_SxCR_CIRC;
    config_.stream->CR  |= DMA_SxCR_EN;

    read_idx_    = 0U;
    initialized_ = true;
    return true;
}

std::size_t UartRxDma::Read(std::span<std::uint8_t> dst) noexcept
{
    if (!initialized_ || dst.empty())
    {
        return 0U;
    }

    // Recover from an overrun / framing error (flags are cleared by SR read followed by DR read)
    if ((config_.usart->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U)
    {
        (void)config_.usart->SR;
        (void)config_.usart->DR;
    }

    const std::size_t ndtr      = config_.stream->NDTR;
    const std::size_t write_idx = (kRingSize - ndtr) % kRingSize;

    std::size_t n = 0U;
    while (read_idx_ != write_idx && n < dst.size())
    {
        dst[n++]  = ring_[read_idx_];
        read_idx_ = (read_idx_ + 1U) % kRingSize;
    }
    return n;
}

} // namespace Drone::Hal::Stm32f4
