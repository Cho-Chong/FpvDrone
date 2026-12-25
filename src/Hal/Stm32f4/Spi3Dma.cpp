#include "Hal/Stm32f4/Spi3Dma.h"

#include "FreeRTOS.h"
#include "task.h"

namespace Drone::Hal::Stm32f4
{

namespace
{
constexpr std::uint32_t kDmaIrqPriority = 7U; // >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5)
constexpr std::uint32_t kDmaTimeoutMs   = 100U;
constexpr std::uint8_t  kDummyTxByte    = 0xFFU;

// Static SRAM locations for non-incrementing DMA transfers (never in CCMRAM)
std::uint8_t g_dummy_rx = 0U;
std::uint8_t g_dummy_tx = kDummyTxByte;

Spi3Dma* g_active_spi3 = nullptr;

void EnableGpioClock(const GPIO_TypeDef* port) noexcept
{
    if (port == GPIOA)      { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; }
    else if (port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; }
    else if (port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; }
    else if (port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; }
    else if (port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; }
}

void ConfigGpioAf6(GPIO_TypeDef* port, std::uint8_t pin, bool pull_up) noexcept
{
    const std::uint32_t shift2 = static_cast<std::uint32_t>(pin) * 2U;
    port->MODER   = (port->MODER   & ~(0x3U << shift2)) | (0x2U << shift2); // Alternate function
    port->OTYPER &= ~(1U << pin);                                           // Push-pull
    port->OSPEEDR = (port->OSPEEDR & ~(0x3U << shift2)) | (0x2U << shift2); // High speed
    port->PUPDR   = (port->PUPDR   & ~(0x3U << shift2)) | ((pull_up ? 0x1U : 0x0U) << shift2);

    const std::uint32_t afr_idx   = pin / 8U;
    const std::uint32_t afr_shift = (static_cast<std::uint32_t>(pin) % 8U) * 4U;
    port->AFR[afr_idx] = (port->AFR[afr_idx] & ~(0xFU << afr_shift)) | (6U << afr_shift); // AF6 = SPI3
}

void DisableDmaStream(DMA_Stream_TypeDef* stream) noexcept
{
    stream->CR &= ~DMA_SxCR_EN;
    while ((stream->CR & DMA_SxCR_EN) != 0U)
    {
    }
}
} // namespace

Spi3Dma::Spi3Dma(const Spi3Config& config) noexcept
    : config_(config)
{
}

void Spi3Dma::Init() noexcept
{
    if (initialized_)
    {
        return;
    }

    g_active_spi3 = this;

    // 1. Enable peripheral clocks for configured GPIO ports, DMA1, and SPI3
    EnableGpioClock(config_.sck_port);
    EnableGpioClock(config_.miso_port);
    EnableGpioClock(config_.mosi_port);
    EnableGpioClock(config_.cs_port);
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_SPI3EN;
    (void)RCC->APB1ENR;

    // 2. Configure CS pin as push-pull output, idle HIGH before enabling output
    const std::uint32_t cs_shift2 = static_cast<std::uint32_t>(config_.cs_pin) * 2U;
    config_.cs_port->BSRR    = (1U << config_.cs_pin);
    config_.cs_port->MODER   = (config_.cs_port->MODER   & ~(0x3U << cs_shift2)) | (0x1U << cs_shift2);
    config_.cs_port->OTYPER &= ~(1U << config_.cs_pin);
    config_.cs_port->OSPEEDR = (config_.cs_port->OSPEEDR & ~(0x3U << cs_shift2)) | (0x2U << cs_shift2);
    config_.cs_port->PUPDR   = (config_.cs_port->PUPDR   & ~(0x3U << cs_shift2));

    // 3. Configure SCK, MISO, MOSI as AF6 (SPI3)
    ConfigGpioAf6(config_.sck_port,  config_.sck_pin,  false);
    ConfigGpioAf6(config_.miso_port, config_.miso_pin, config_.miso_pull_up);
    ConfigGpioAf6(config_.mosi_port, config_.mosi_pin, false);

    // 4. Configure SPI3: Master, Mode 0 (CPOL=0, CPHA=0), 8-bit, MSB-first, software NSS, slow clock
    SPI3->CR1 = 0U;
    SPI3->CR2 = 0U;
    // BR = 6 (/128): 125 kHz @ 16 MHz APB1, 328 kHz @ 42 MHz APB1 (always <= 400 kHz)
    SPI3->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (6U << SPI_CR1_BR_Pos);
    SPI3->CR1 |= SPI_CR1_SPE;

    // 5. Configure DMA1_Stream2 NVIC interrupt (SPI3_RX TC)
    DisableDmaStream(DMA1_Stream2);
    DisableDmaStream(DMA1_Stream7);
    NVIC_SetPriority(DMA1_Stream2_IRQn, kDmaIrqPriority);
    NVIC_EnableIRQ(DMA1_Stream2_IRQn);

    initialized_ = true;
}

void Spi3Dma::SetBaudPrescaler(std::uint32_t br_bits) noexcept
{
    while ((SPI3->SR & SPI_SR_BSY) != 0U)
    {
    }
    SPI3->CR1 &= ~SPI_CR1_SPE;
    SPI3->CR1 = (SPI3->CR1 & ~SPI_CR1_BR_Msk) | ((br_bits & 0x7U) << SPI_CR1_BR_Pos);
    SPI3->CR1 |= SPI_CR1_SPE;
}

void Spi3Dma::SetSlowClock() noexcept
{
    // /128 -> 125 kHz @ 16 MHz APB1, 328 kHz @ 42 MHz APB1
    SetBaudPrescaler(6U);
}

void Spi3Dma::SetFastClock() noexcept
{
    // /4 -> 4 MHz @ 16 MHz APB1, 10.5 MHz @ 42 MHz APB1
    SetBaudPrescaler(1U);
}

void Spi3Dma::CsLow() noexcept
{
    config_.cs_port->BSRR = (1U << (config_.cs_pin + 16U));
}

void Spi3Dma::CsHigh() noexcept
{
    config_.cs_port->BSRR = (1U << config_.cs_pin);
}

std::uint8_t Spi3Dma::TransferByte(std::uint8_t tx) noexcept
{
    while ((SPI3->SR & SPI_SR_TXE) == 0U)
    {
    }
    *reinterpret_cast<volatile std::uint8_t*>(&SPI3->DR) = tx;

    while ((SPI3->SR & SPI_SR_RXNE) == 0U)
    {
    }
    return *reinterpret_cast<volatile std::uint8_t*>(&SPI3->DR);
}

bool Spi3Dma::TransferBlockDma(
    const std::uint8_t* tx_buf,
    std::uint8_t* rx_buf,
    std::size_t len) noexcept
{
    if (!initialized_ || len == 0U || len > 65535U)
    {
        return false;
    }

    // Drain any stale RX data & clear overrun flag
    while ((SPI3->SR & SPI_SR_BSY) != 0U)
    {
    }
    (void)SPI3->DR;
    (void)SPI3->SR;

    DisableDmaStream(DMA1_Stream2);
    DisableDmaStream(DMA1_Stream7);

    // Clear all pending DMA1 Stream 2 (LIFCR) and Stream 7 (HIFCR) flags
    DMA1->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
    DMA1->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 | DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;

    // Configure RX: DMA1_Stream2, Channel 0, Peripheral -> Memory
    DMA1_Stream2->PAR  = reinterpret_cast<std::uintptr_t>(&SPI3->DR);
    DMA1_Stream2->M0AR = reinterpret_cast<std::uintptr_t>(rx_buf != nullptr ? rx_buf : &g_dummy_rx);
    DMA1_Stream2->NDTR = static_cast<std::uint32_t>(len);
    DMA1_Stream2->FCR  = 0U; // Direct mode
    std::uint32_t rx_cr = (0U << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL_0 | DMA_SxCR_TCIE | DMA_SxCR_TEIE;
    if (rx_buf != nullptr)
    {
        rx_cr |= DMA_SxCR_MINC;
    }
    DMA1_Stream2->CR = rx_cr;

    // Configure TX: DMA1_Stream7, Channel 0, Memory -> Peripheral
    DMA1_Stream7->PAR  = reinterpret_cast<std::uintptr_t>(&SPI3->DR);
    DMA1_Stream7->M0AR = reinterpret_cast<std::uintptr_t>(tx_buf != nullptr ? tx_buf : &g_dummy_tx);
    DMA1_Stream7->NDTR = static_cast<std::uint32_t>(len);
    DMA1_Stream7->FCR  = 0U;
    std::uint32_t tx_cr = (0U << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_DIR_0 | DMA_SxCR_PL_0;
    if (tx_buf != nullptr)
    {
        tx_cr |= DMA_SxCR_MINC;
    }
    DMA1_Stream7->CR = tx_cr;

    const bool use_rtos = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    if (use_rtos)
    {
        // Clear any leftover notification before starting DMA
        (void)ulTaskNotifyTake(pdTRUE, 0);
        waiting_task_ = static_cast<void*>(xTaskGetCurrentTaskHandle());
    }
    else
    {
        waiting_task_ = nullptr;
    }

    // Enable RX DMA first, then TX DMA, then SPI3 DMA requests
    DMA1_Stream2->CR |= DMA_SxCR_EN;
    DMA1_Stream7->CR |= DMA_SxCR_EN;
    SPI3->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;

    bool ok = true;
    if (use_rtos)
    {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(kDmaTimeoutMs)) == 0U)
        {
            ok = false;
        }
    }
    else
    {
        std::uint32_t guard = 2000000U;
        while (((DMA1->LISR & (DMA_LISR_TCIF2 | DMA_LISR_TEIF2)) == 0U) && (guard-- > 0U))
        {
        }
        if ((DMA1->LISR & DMA_LISR_TCIF2) == 0U)
        {
            ok = false;
        }
    }

    // Wait for SPI3 shift register to finish, then clean up DMA requests
    while ((SPI3->SR & SPI_SR_BSY) != 0U)
    {
    }
    SPI3->CR2 &= ~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    DisableDmaStream(DMA1_Stream2);
    DisableDmaStream(DMA1_Stream7);
    waiting_task_ = nullptr;

    return ok;
}

void Spi3Dma::HandleRxDmaIrq() noexcept
{
    const std::uint32_t lisr = DMA1->LISR;
    if ((lisr & (DMA_LISR_TCIF2 | DMA_LISR_TEIF2)) != 0U)
    {
        DMA1->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 | DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;

        if (waiting_task_ != nullptr)
        {
            BaseType_t higher_prio_woken = pdFALSE;
            auto task = static_cast<TaskHandle_t>(waiting_task_);
            waiting_task_ = nullptr;
            vTaskNotifyGiveFromISR(task, &higher_prio_woken);
            portYIELD_FROM_ISR(higher_prio_woken);
        }
    }
}

} // namespace Drone::Hal::Stm32f4

extern "C" void DMA1_Stream2_IRQHandler(void)
{
    if (Drone::Hal::Stm32f4::g_active_spi3 != nullptr)
    {
        Drone::Hal::Stm32f4::g_active_spi3->HandleRxDmaIrq();
    }
}
