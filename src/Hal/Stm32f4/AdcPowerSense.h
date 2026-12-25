#pragma once

#include <cstdint>

#include "stm32f4xx.h"

#include "Interfaces/IPowerSense.h"

namespace Drone::Hal::Stm32f4
{

struct AdcChannelPin
{
    GPIO_TypeDef* port    = nullptr;
    std::uint8_t  pin     = 0U;
    std::uint8_t  channel = 0U; // STM32F4 ADC1 channel (0..15)
};

struct AdcPowerConfig
{
    AdcChannelPin vbat;
    AdcChannelPin curr;
    AdcChannelPin rssi;

    float vref_v             = 3.3f;
    float vbat_scale         = 11.0f;  // Matek F405-CTR 1K:10K divider (calibrate with multimeter)
    float curr_amps_per_volt = 55.87f; // 1000 / 17.9 mV/A (Betaflight scale 179, ~184 A @ 3.3 V)
    float curr_offset_v      = 0.0f;
};

/**
 * Boilerplate STM32F4 ADC1 + DMA2_Stream0 (Channel 0, circular scan) power sensing driver.
 *
 * DMA2 Mapping (RM0090 Table 44, p. 310 — conflict-free with SPI1 on S2/S5 and TIM8 on S1/3/4/7):
 *   ADC1 = DMA2_Stream0, Channel 0 (Circular mode, continuous background scan into dma_buf_[3])
 */
class AdcPowerSense final : public IPowerSense
{
public:
    explicit AdcPowerSense(const AdcPowerConfig& config) noexcept;

    bool Init() noexcept override;
    bool ReadSample(PowerSample& out) noexcept override;
    bool IsInitialized() const noexcept override { return initialized_; }

private:
    AdcPowerConfig         config_;
    bool                   initialized_ = false;
    volatile std::uint16_t dma_buf_[3]{}; // [0]=VBAT, [1]=CURR, [2]=RSSI (must stay in SRAM, not CCMRAM)
};

} // namespace Drone::Hal::Stm32f4
