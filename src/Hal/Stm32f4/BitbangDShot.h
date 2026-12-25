#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "stm32f4xx.h"

#include "Interfaces/IMotorOutput.h"

namespace Drone::Hal::Stm32f4
{

struct BitbangDShotConfig
{
    GPIO_TypeDef* port;                                              // Single GPIO port for all 4 motors (GPIOC on Matek F405-CTR)
    std::array<std::uint8_t, IMotorOutput::kQuadMotorCount> pins;    // Physical pin numbers {6, 7, 8, 9} for S1..S4
    bool          bidirectional = true;                              // true = Bidirectional DShot600 (inverted + GCR eRPM RX)
    std::uint8_t  motor_poles   = 14U;                               // Magnet count for eRPM -> mechanical RPM (14 for 22xx/23xx)
};

/**
 * STM32F4 Hardware-Paced GPIO Bit-Bang DShot600 + Bidirectional DShot Driver (Option B2).
 *
 * Why TIM8_UP + DMA2_Stream1 (Channel 7):
 * - On STM32F405 (RM0090 Fig. 33), ONLY DMA2 has an AHB1 peripheral port capable of
 *   accessing GPIOx->BSRR and GPIOx->IDR (DMA1 is restricted to APB1).
 * - Avoids all per-channel timer/DMA conflicts across PC6..PC9 by driving all 4 pins
 *   simultaneously on a single GPIO port using one timer update DMA stream.
 * - DMA2 allocation remains 100% conflict-free:
 *     Stream 0: ADC1 (AdcPowerSense)
 *     Stream 1: TIM8_UP (BitbangDShot TX -> RX)
 *     Stream 2/5: SPI1 RX/TX (Mpu6000 IMU)
 *
 * Timing at 168 MHz (TIM8CLK = 168 MHz):
 * - TX: 4.800 MHz (ARR = 34, 8 slots/bit = 0.00% baud error, exact 37.5% / 75.0% duty),
 *       130 x 32-bit BSRR transfers = 27.1 us.
 * - RX (when bidirectional): DMA2_Stream1 TC ISR flips PC6..PC9 to Input (pull-ups active)
 *       and samples GPIOC->IDR at 6.000 MHz (ARR = 27, 8x oversampling of 750 kbps GCR)
 *       for 408 x 16-bit samples = 68.0 us (~95.1 us total TX+RX, well inside 125 us 8 kHz tick).
 */
class BitbangDShot final : public IMotorOutput
{
public:
    static constexpr std::size_t  kTxSlotsPerBit = 8U;
    static constexpr std::size_t  kDShotBits     = 16U;
    static constexpr std::size_t  kTxTailSlots   = 2U;
    static constexpr std::size_t  kTxSlotCount   = (kDShotBits * kTxSlotsPerBit) + kTxTailSlots; // 130 words (520 B)

    static constexpr std::uint8_t kRxOversample  = 8U;   // 6.0 MHz / 750 kbps = 8 samples per GCR bit
    static constexpr std::size_t  kRxSampleCount = 408U; // 68.0 us capture window (816 B)

    explicit BitbangDShot(const BitbangDShotConfig& config) noexcept;

    bool Init() noexcept override;
    bool IsBidirectional() const noexcept override { return config_.bidirectional; }
    bool WriteDShotFrames(std::span<const std::uint16_t> frames) noexcept override;
    bool ReadMotorRpms(std::span<std::uint32_t> rpms_out) noexcept override;

    // Invoked by DMA2_Stream1_IRQHandler
    void HandleDmaIrq() noexcept;

private:
    enum class Phase : std::uint8_t
    {
        Idle = 0U,
        Tx   = 1U,
        Rx   = 2U,
    };

    BitbangDShotConfig config_;
    bool               initialized_  = false;
    volatile bool      busy_         = false;
    volatile bool      rx_ready_     = false;
    bool               ever_decoded_ = false;
    volatile Phase     phase_        = Phase::Idle;

    std::uint32_t tx_arr_ = 34U; // 168 MHz / 4.8 MHz - 1
    std::uint32_t rx_arr_ = 27U; // 168 MHz / 6.0 MHz - 1

    std::array<std::uint16_t, kQuadMotorCount> pin_masks_{};
    std::array<std::uint32_t, kQuadMotorCount> pin_idle_bsrr_{};
    std::uint32_t all_active_bsrr_  = 0U;
    std::uint32_t all_idle_bsrr_    = 0U;
    std::uint32_t moder_clear_mask_ = 0U;
    std::uint32_t moder_output_bits_= 0U;

    // Static AHB SRAM buffers (BitbangDShot is instantiated in BSS, never in CCMRAM)
    alignas(4) std::array<std::uint32_t, kTxSlotCount>   tx_bsrr_buf_{};
    alignas(4) std::array<std::uint16_t, kRxSampleCount> rx_idr_buf_{};

    std::array<std::uint32_t, kQuadMotorCount> latest_rpms_{0U, 0U, 0U, 0U};
};

} // namespace Drone::Hal::Stm32f4
