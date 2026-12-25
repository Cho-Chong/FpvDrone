#include "Hal/Stm32f4/Spi1Dma.h"

namespace Drone::Hal::Stm32f4
{

namespace
{
constexpr std::uint32_t kSpi1DmaIrqPriority = 1U; // < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5)
constexpr std::uint8_t  kDummyTxByte        = 0xFFU;

// Static SRAM locations for non-incrementing DMA transfers (never in CCMRAM)
std::uint8_t g_spi1_dummy_rx = 0U;
std::uint8_t g_spi1_dummy_tx = kDummyTxByte;

Spi1Dma* g_active_spi1 = nullptr;

void EnableGpioClock(const GPIO_TypeDef* port) noexcept
{
    if (port == GPIOA)      { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; }
    else if (port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; }
    else if (port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; }
    else if (port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; }
    else if (port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; }
}

void ConfigGpioAf5(GPIO_TypeDef* port, std::uint8_t pin, bool pull_up) noexcept
{
    const std::uint32_t shift2 = static_cast<std::uint32_t>(pin) * 2U;
    port->MODER   = (port->MODER   & ~(0x3U << shift2)) | (0x2U << shift2); // Alternate function
    port->OTYPER &= ~(1U << pin);                                           // Push-pull
    port->OSPEEDR = (port->OSPEEDR & ~(0x3U << shift2)) | (0x2U << shift2); // High speed
    port->PUPDR   = (port->PUPDR   & ~(0x3U << shift2)) | ((pull_up ? 0x1U : 0x0U) << shift2);

    const std::uint32_t afr_idx   = pin / 8U;
    const std::uint32_t afr_shift = (static_cast<std::uint32_t>(pin) % 8U) * 4U;
    port->AFR[afr_idx] = (port->AFR[afr_idx] & ~(0xFU << afr_shift)) | (5U << afr_shift); // AF5 = SPI1
}

void DisableDmaStream(DMA_Stream_TypeDef* stream) noexcept
{
    stream->CR &= ~DMA_SxCR_EN;
    while ((stream->CR & DMA_SxCR_EN) != 0U)
    {
    }
}
} // namespace

Spi1Dma::Spi1Dma(const Spi1Config& config) noexcept
    : config_(config)
{
}

void Spi1Dma::Init() noexcept
{
    if (initialized_)
    {
        return;
    }

    g_active_spi1 = this;

    // 1. Enable clocks: GPIO ports, DMA2, SPI1 (APB2 = 84 MHz)
    EnableGpioClock(config_.sck_port);
    EnableGpioClock(config_.miso_port);
    EnableGpioClock(config_.mosi_port);
    EnableGpioClock(config_.cs_port);
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
    (void)RCC->APB2ENR;

    // 2. Configure CS pin as push-pull output, idle HIGH before enabling output
    const std::uint32_t cs_shift2 = static_cast<std::uint32_t>(config_.cs_pin) * 2U;
    config_.cs_port->BSRR    = (1U << config_.cs_pin);
    config_.cs_port->MODER   = (config_.cs_port->MODER   & ~(0x3U << cs_shift2)) | (0x1U << cs_shift2);
    config_.cs_port->OTYPER &= ~(1U << config_.cs_pin);
    config_.cs_port->OSPEEDR = (config_.cs_port->OSPEEDR & ~(0x3U << cs_shift2)) | (0x2U << cs_shift2);
    config_.cs_port->PUPDR   = (config_.cs_port->PUPDR   & ~(0x3U << cs_shift2));

    // 3. Configure SCK, MISO, MOSI as AF5 (SPI1)
    ConfigGpioAf5(config_.sck_port,  config_.sck_pin,  false);
    ConfigGpioAf5(config_.miso_port, config_.miso_pin, config_.miso_pull_up);
    ConfigGpioAf5(config_.mosi_port, config_.mosi_pin, false);

    // 4. Configure SPI1: Master, 8-bit, MSB-first, software NSS, slow init clock
    SPI1->CR1 = 0U;
    SPI1->CR2 = 0U;
    std::uint32_t cr1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (6U << SPI_CR1_BR_Pos); // /128 = 656 kHz
    if (config_.mode3)
    {
        cr1 |= SPI_CR1_CPOL | SPI_CR1_CPHA;
    }
    SPI1->CR1 = cr1;
    SPI1->CR1 |= SPI_CR1_SPE;

    // 5. Configure DMA2_Stream2 NVIC interrupt (SPI1_RX TC @ NVIC Prio 1, bare-metal)
    DisableDmaStream(DMA2_Stream2);
    DisableDmaStream(DMA2_Stream5);
    NVIC_SetPriority(DMA2_Stream2_IRQn, kSpi1DmaIrqPriority);
    NVIC_EnableIRQ(DMA2_Stream2_IRQn);

    busy_        = false;
    initialized_ = true;
}

void Spi1Dma::SetBaudPrescaler(std::uint32_t br_bits) noexcept
{
    while ((SPI1->SR & SPI_SR_BSY) != 0U)
    {
    }
    SPI1->CR1 &= ~SPI_CR1_SPE;
    SPI1->CR1 = (SPI1->CR1 & ~SPI_CR1_BR_Msk) | ((br_bits & 0x7U) << SPI_CR1_BR_Pos);
    SPI1->CR1 |= SPI_CR1_SPE;
}

void Spi1Dma::SetSlowClock() noexcept
{
    // /128 -> 656 kHz @ 84 MHz APB2 (125 kHz @ 16 MHz HSI)
    SetBaudPrescaler(6U);
}

void Spi1Dma::SetFastClock() noexcept
{
    // /8 -> 10.5 MHz @ 84 MHz APB2 (2 MHz @ 16 MHz HSI) — within 20 MHz MPU-6000 read spec
    SetBaudPrescaler(2U);
}

void Spi1Dma::CsLow() noexcept
{
    config_.cs_port->BSRR = (1U << (config_.cs_pin + 16U));
}

void Spi1Dma::CsHigh() noexcept
{
    config_.cs_port->BSRR = (1U << config_.cs_pin);
}

std::uint8_t Spi1Dma::TransferByte(std::uint8_t tx) noexcept
{
    while ((SPI1->SR & SPI_SR_TXE) == 0U)
    {
    }
    *reinterpret_cast<volatile std::uint8_t*>(&SPI1->DR) = tx;

    while ((SPI1->SR & SPI_SR_RXNE) == 0U)
    {
    }
    return *reinterpret_cast<volatile std::uint8_t*>(&SPI1->DR);
}

void Spi1Dma::ArmDmaStreams(
    const std::uint8_t* tx_buf,
    std::uint8_t* rx_buf,
    std::size_t len,
    bool enable_irq) noexcept
{
    // Drain stale RX data & clear overrun flag
    while ((SPI1->SR & SPI_SR_BSY) != 0U)
    {
    }
    (void)SPI1->DR;
    (void)SPI1->SR;

    DisableDmaStream(DMA2_Stream2);
    DisableDmaStream(DMA2_Stream5);

    // Clear all pending DMA2 Stream 2 (LIFCR) and Stream 5 (HIFCR) flags
    DMA2->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
    DMA2->HIFCR = DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5;

    // Configure RX: DMA2_Stream2, Channel 3, Peripheral -> Memory, High priority
    DMA2_Stream2->PAR  = reinterpret_cast<std::uintptr_t>(&SPI1->DR);
    DMA2_Stream2->M0AR = reinterpret_cast<std::uintptr_t>(rx_buf != nullptr ? rx_buf : &g_spi1_dummy_rx);
    DMA2_Stream2->NDTR = static_cast<std::uint32_t>(len);
    DMA2_Stream2->FCR  = 0U; // Direct mode
    std::uint32_t rx_cr = (3U << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL_1;
    if (enable_irq)
    {
        rx_cr |= DMA_SxCR_TCIE | DMA_SxCR_TEIE;
    }
    if (rx_buf != nullptr)
    {
        rx_cr |= DMA_SxCR_MINC;
    }
    DMA2_Stream2->CR = rx_cr;

    // Configure TX: DMA2_Stream5, Channel 3, Memory -> Peripheral, High priority
    DMA2_Stream5->PAR  = reinterpret_cast<std::uintptr_t>(&SPI1->DR);
    DMA2_Stream5->M0AR = reinterpret_cast<std::uintptr_t>(tx_buf != nullptr ? tx_buf : &g_spi1_dummy_tx);
    DMA2_Stream5->NDTR = static_cast<std::uint32_t>(len);
    DMA2_Stream5->FCR  = 0U;
    std::uint32_t tx_cr = (3U << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_DIR_0 | DMA_SxCR_PL_1;
    if (tx_buf != nullptr)
    {
        tx_cr |= DMA_SxCR_MINC;
    }
    DMA2_Stream5->CR = tx_cr;

    // Enable RX DMA first, then TX DMA, then SPI1 DMA requests
    DMA2_Stream2->CR |= DMA_SxCR_EN;
    DMA2_Stream5->CR |= DMA_SxCR_EN;
    SPI1->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
}

bool Spi1Dma::TransferBlockDma(
    const std::uint8_t* tx_buf,
    std::uint8_t* rx_buf,
    std::size_t len) noexcept
{
    if (!initialized_ || busy_ || len == 0U || len > 65535U)
    {
        return false;
    }

    busy_ = true;
    ArmDmaStreams(tx_buf, rx_buf, len, false);

    std::uint32_t guard = 500000U;
    while (((DMA2->LISR & (DMA_LISR_TCIF2 | DMA_LISR_TEIF2)) == 0U) && (guard-- > 0U))
    {
    }
    const bool ok = ((DMA2->LISR & DMA_LISR_TCIF2) != 0U);

    while ((SPI1->SR & SPI_SR_BSY) != 0U)
    {
    }
    SPI1->CR2 &= ~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    DisableDmaStream(DMA2_Stream2);
    DisableDmaStream(DMA2_Stream5);
    DMA2->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
    busy_ = false;

    return ok;
}

bool Spi1Dma::StartTransferDmaAsync(
    const std::uint8_t* tx_buf,
    std::uint8_t* rx_buf,
    std::size_t len,
    DmaCompleteCallback on_complete,
    void* ctx) noexcept
{
    if (!initialized_ || busy_ || len == 0U || len > 65535U)
    {
        return false;
    }

    on_complete_ = on_complete;
    cb_ctx_      = ctx;
    busy_        = true;

    ArmDmaStreams(tx_buf, rx_buf, len, true);
    return true;
}

void Spi1Dma::HandleRxDmaIrq() noexcept
{
    const std::uint32_t lisr = DMA2->LISR;
    if ((lisr & (DMA_LISR_TCIF2 | DMA_LISR_TEIF2)) != 0U)
    {
        const bool ok = ((lisr & DMA_LISR_TCIF2) != 0U) && ((lisr & DMA_LISR_TEIF2) == 0U);
        DMA2->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;

        while ((SPI1->SR & SPI_SR_BSY) != 0U)
        {
        }
        SPI1->CR2 &= ~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
        DisableDmaStream(DMA2_Stream2);
        DisableDmaStream(DMA2_Stream5);

        DmaCompleteCallback cb = on_complete_;
        void* ctx              = cb_ctx_;
        on_complete_           = nullptr;
        cb_ctx_                = nullptr;
        busy_                  = false;

        if (cb != nullptr)
        {
            cb(ctx, ok);
        }
    }
}

} // namespace Drone::Hal::Stm32f4

extern "C" void DMA2_Stream2_IRQHandler(void)
{
    if (Drone::Hal::Stm32f4::g_active_spi1 != nullptr)
    {
        Drone::Hal::Stm32f4::g_active_spi1->HandleRxDmaIrq();
    }
}
