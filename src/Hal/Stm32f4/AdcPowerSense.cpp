#include "Hal/Stm32f4/AdcPowerSense.h"

#include <cstdint>

#include "Logging/Logger.h"

namespace Drone::Hal::Stm32f4
{

namespace
{
constexpr float        kAdcMaxCount   = 4095.0f; // 12-bit ADC full scale
constexpr std::uint8_t kSample480Cyc  = 7U;      // 480 ADC clock cycles (~23 us/ch @ 21 MHz)

void EnableGpioClock(const GPIO_TypeDef* port) noexcept
{
    if (port == GPIOA)      { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; }
    else if (port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; }
    else if (port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; }
    else if (port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; }
    else if (port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; }
}

void ConfigAnalogPin(const AdcChannelPin& pin) noexcept
{
    if (pin.port == nullptr)
    {
        return;
    }
    EnableGpioClock(pin.port);
    const std::uint32_t shift2 = static_cast<std::uint32_t>(pin.pin) * 2U;
    pin.port->MODER |= (0x3U << shift2);  // Analog mode (11)
    pin.port->PUPDR &= ~(0x3U << shift2); // No pull-up/pull-down (00)
}

void SetAdc1SampleTime(std::uint8_t channel, std::uint8_t cycles_code) noexcept
{
    const std::uint32_t code = static_cast<std::uint32_t>(cycles_code & 0x7U);
    if (channel >= 10U)
    {
        const std::uint32_t shift = static_cast<std::uint32_t>(channel - 10U) * 3U;
        ADC1->SMPR1 = (ADC1->SMPR1 & ~(0x7U << shift)) | (code << shift);
    }
    else
    {
        const std::uint32_t shift = static_cast<std::uint32_t>(channel) * 3U;
        ADC1->SMPR2 = (ADC1->SMPR2 & ~(0x7U << shift)) | (code << shift);
    }
}

void DisableDmaStream(DMA_Stream_TypeDef* stream) noexcept
{
    stream->CR &= ~DMA_SxCR_EN;
    while ((stream->CR & DMA_SxCR_EN) != 0U)
    {
    }
}
} // namespace

AdcPowerSense::AdcPowerSense(const AdcPowerConfig& config) noexcept
    : config_(config)
{
}

bool AdcPowerSense::Init() noexcept
{
    if (initialized_)
    {
        return true;
    }

    if (config_.vbat.port == nullptr || config_.curr.port == nullptr || config_.rssi.port == nullptr)
    {
        Logger::Instance().Error(0U, "adc: invalid power sense pin config");
        return false;
    }

    // 1. Configure VBAT (PC5), CURR (PC4), RSSI (PB1) pins as Analog inputs
    ConfigAnalogPin(config_.vbat);
    ConfigAnalogPin(config_.curr);
    ConfigAnalogPin(config_.rssi);

    // 2. Enable DMA2 and ADC1 clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;

    // 3. Configure ADC common prescaler: PCLK2 / 4 (84 MHz / 4 = 21 MHz, max 36 MHz)
    ADC->CCR = (ADC->CCR & ~ADC_CCR_ADCPRE) | ADC_CCR_ADCPRE_0;

    // 4. Configure DMA2_Stream0, Channel 0: Peripheral -> Memory, 16-bit, MINC, Circular
    //    (RM0090 Table 44: ADC1 = DMA2_Stream0 Ch 0; low priority so SPI1 DMA stays highest)
    DisableDmaStream(DMA2_Stream0);
    DMA2->LIFCR = DMA_LIFCR_CTCIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CFEIF0;

    DMA2_Stream0->PAR  = reinterpret_cast<std::uintptr_t>(&ADC1->DR);
    DMA2_Stream0->M0AR = reinterpret_cast<std::uintptr_t>(dma_buf_);
    DMA2_Stream0->NDTR = 3U;
    DMA2_Stream0->FCR  = 0U; // Direct mode
    DMA2_Stream0->CR   = (0U << DMA_SxCR_CHSEL_Pos)
                       | DMA_SxCR_PSIZE_0
                       | DMA_SxCR_MSIZE_0
                       | DMA_SxCR_MINC
                       | DMA_SxCR_CIRC;
    DMA2_Stream0->CR |= DMA_SxCR_EN;

    // 5. Configure ADC1: 12-bit, 3-channel continuous scan with circular DMA (DDS = 1)
    ADC1->CR2  = 0U;
    ADC1->CR1  = ADC_CR1_SCAN;
    ADC1->SMPR1 = 0U;
    ADC1->SMPR2 = 0U;
    SetAdc1SampleTime(config_.vbat.channel, kSample480Cyc);
    SetAdc1SampleTime(config_.curr.channel, kSample480Cyc);
    SetAdc1SampleTime(config_.rssi.channel, kSample480Cyc);

    ADC1->SQR1 = (3U - 1U) << ADC_SQR1_L_Pos; // L = 2 (3 conversions)
    ADC1->SQR2 = 0U;
    ADC1->SQR3 = (static_cast<std::uint32_t>(config_.vbat.channel & 0x1FU) << 0U)
               | (static_cast<std::uint32_t>(config_.curr.channel & 0x1FU) << 5U)
               | (static_cast<std::uint32_t>(config_.rssi.channel & 0x1FU) << 10U);

    ADC1->CR2 = ADC_CR2_DMA | ADC_CR2_DDS | ADC_CR2_CONT | ADC_CR2_ADON;

    // Allow ADC internal regulator stabilization (>= 3 us per DS8626 tSTAB)
    for (std::uint32_t i = 0U; i < 2000U; ++i)
    {
        asm volatile("nop");
    }

    // 6. Start continuous background conversion into dma_buf_[0..2]
    ADC1->CR2 |= ADC_CR2_SWSTART;

    initialized_ = true;
    Logger::Instance().Info(0U, "adc: power sense ready (ADC1+DMA2_S0: VBAT/CURR/RSSI)");
    return true;
}

bool AdcPowerSense::ReadSample(PowerSample& out) noexcept
{
    if (!initialized_)
    {
        out.valid = false;
        return false;
    }

    const std::uint16_t raw_vbat = dma_buf_[0];
    const std::uint16_t raw_curr = dma_buf_[1];
    const std::uint16_t raw_rssi = dma_buf_[2];

    const float v_per_lsb  = config_.vref_v / kAdcMaxCount;
    const float vbat_pin_v = static_cast<float>(raw_vbat) * v_per_lsb;
    const float curr_pin_v = static_cast<float>(raw_curr) * v_per_lsb;
    const float rssi_pin_v = static_cast<float>(raw_rssi) * v_per_lsb;

    out.raw_vbat  = raw_vbat;
    out.raw_curr  = raw_curr;
    out.raw_rssi  = raw_rssi;
    out.vbat_v    = vbat_pin_v * config_.vbat_scale;
    out.current_a = (curr_pin_v > config_.curr_offset_v)
                        ? ((curr_pin_v - config_.curr_offset_v) * config_.curr_amps_per_volt)
                        : 0.0f;
    out.rssi_v    = rssi_pin_v;
    out.valid     = true;
    return true;
}

} // namespace Drone::Hal::Stm32f4
