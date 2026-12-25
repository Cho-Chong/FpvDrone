#include "Hal/Stm32f4/BitbangDShot.h"

#include <algorithm>

#include "Drivers/DShotCodec.h"
#include "Logging/Logger.h"

namespace Drone::Hal::Stm32f4
{

namespace
{
constexpr std::uint32_t kDShotDmaIrqPriority = 2U;       // < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5)
constexpr std::uint32_t kTxSlotHz            = 4800000U; // 600 kbps * 8 slots/bit
constexpr std::uint32_t kRxSampleHz          = 6000000U; // 750 kbps * 8x oversampling
constexpr std::uint32_t kTim8UpDmaChannel    = 7U;       // DMA2_Stream1, Channel 7 = TIM8_UP

constexpr std::uint32_t kStream1ClearAllFlags =
    DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1;

BitbangDShot* g_active_dshot = nullptr;

bool EnableGpioClock(const GPIO_TypeDef* port) noexcept
{
    if (port == GPIOA)      { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; return true; }
    else if (port == GPIOB) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; return true; }
    else if (port == GPIOC) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; return true; }
    else if (port == GPIOD) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN; return true; }
    else if (port == GPIOE) { RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN; return true; }
    return false;
}

std::uint32_t GetApb2TimerClockHz() noexcept
{
    // RM0090: TIM8CLK = PCLK2 if APB2 prescaler == 1, else 2 * PCLK2
    const std::uint32_t ppre2 = (RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos;
    if (ppre2 <= 4U)
    {
        return SystemCoreClock;
    }
    return SystemCoreClock >> (ppre2 - 4U);
}

void DisableDmaStream1() noexcept
{
    DMA2_Stream1->CR &= ~DMA_SxCR_EN;
    while ((DMA2_Stream1->CR & DMA_SxCR_EN) != 0U)
    {
    }
}
} // namespace

BitbangDShot::BitbangDShot(const BitbangDShotConfig& config) noexcept
    : config_(config)
{
}

bool BitbangDShot::Init() noexcept
{
    if (initialized_)
    {
        return true;
    }

    if (config_.port == nullptr || !EnableGpioClock(config_.port))
    {
        Logger::Instance().Error(0U, "dshot: invalid GPIO port");
        return false;
    }

    for (const std::uint8_t pin : config_.pins)
    {
        if (pin > 15U)
        {
            Logger::Instance().Error(0U, "dshot: invalid GPIO pin (>15)");
            return false;
        }
    }

    // 1. Enable DMA2 (AHB1) and TIM8 (APB2) clocks
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
    (void)RCC->APB2ENR;

    // 2. Compute timer auto-reload counts from live APB2 timer clock (168 MHz -> tx_arr=34, rx_arr=27)
    const std::uint32_t tim_clk = GetApb2TimerClockHz();
    tx_arr_ = std::max<std::uint32_t>(2U, (tim_clk + (kTxSlotHz / 2U)) / kTxSlotHz) - 1U;
    rx_arr_ = std::max<std::uint32_t>(2U, (tim_clk + (kRxSampleHz / 2U)) / kRxSampleHz) - 1U;

    // 3. Precompute GPIO BSRR and MODER masks for all 4 motor pins
    std::uint32_t all_set_mask   = 0U;
    std::uint32_t all_reset_mask = 0U;
    moder_clear_mask_            = 0U;
    moder_output_bits_           = 0U;

    for (std::size_t i = 0U; i < kQuadMotorCount; ++i)
    {
        const std::uint8_t  pin      = config_.pins[i];
        const std::uint32_t set_bit  = (1UL << pin);
        const std::uint32_t rst_bit  = (1UL << (pin + 16U));
        const std::uint32_t shift2   = static_cast<std::uint32_t>(pin) * 2U;

        pin_masks_[i]      = static_cast<std::uint16_t>(set_bit);
        pin_idle_bsrr_[i]  = config_.bidirectional ? set_bit : rst_bit;
        all_set_mask      |= set_bit;
        all_reset_mask    |= rst_bit;
        moder_clear_mask_ |= (0x3UL << shift2);
        moder_output_bits_|= (0x1UL << shift2);
    }

    // Normal DShot: idle LOW, active HIGH. Bidirectional DShot: idle HIGH, active LOW.
    all_active_bsrr_ = config_.bidirectional ? all_reset_mask : all_set_mask;
    all_idle_bsrr_   = config_.bidirectional ? all_set_mask   : all_reset_mask;

    // 4. Pre-latch idle level on BSRR BEFORE enabling GPIO output buffers (zero boot glitch!)
    GPIO_TypeDef* const port = config_.port;
    port->BSRR   = all_idle_bsrr_;
    port->OTYPER &= ~all_set_mask; // Push-pull

    std::uint32_t ospeedr = port->OSPEEDR & ~moder_clear_mask_;
    std::uint32_t pupdr   = port->PUPDR   & ~moder_clear_mask_;
    const std::uint32_t pull_mode = config_.bidirectional ? 0x1UL : 0x2UL; // Pull-up (BDShot) or pull-down (DShot)
    for (const std::uint8_t pin : config_.pins)
    {
        const std::uint32_t shift2 = static_cast<std::uint32_t>(pin) * 2U;
        ospeedr |= (0x3UL << shift2);      // Very high speed for clean 600 kbps edges
        pupdr   |= (pull_mode << shift2);  // Holds idle level steady during BDShot TX->RX turnaround
    }
    port->OSPEEDR = ospeedr;
    port->PUPDR   = pupdr;
    port->MODER   = (port->MODER & ~moder_clear_mask_) | moder_output_bits_;

    // 5. Pre-populate invariant slots of tx_bsrr_buf_ so 8 kHz Update() only writes 32 words!
    //    Within each 8-slot bit:
    //      slot 0   = all_active_bsrr_ (leading edge of every bit)
    //      slot 3   = idle mask for '0' bits (3/8 = 37.5% = 625 ns) [filled per frame]
    //      slot 6   = idle mask for '1' bits (6/8 = 75.0% = 1250 ns) [filled per frame]
    //      slots 1,2,4,5,7 = 0 (BSRR no-op)
    tx_bsrr_buf_.fill(0U);
    for (std::size_t bit = 0U; bit < kDShotBits; ++bit)
    {
        tx_bsrr_buf_[bit * kTxSlotsPerBit] = all_active_bsrr_;
    }
    tx_bsrr_buf_[kDShotBits * kTxSlotsPerBit + 0U] = all_idle_bsrr_;
    tx_bsrr_buf_[kDShotBits * kTxSlotsPerBit + 1U] = all_idle_bsrr_;
    rx_idr_buf_.fill(0xFFFFU);

    // 6. Reset TIM8 and DMA2_Stream1, then enable bare-metal DMA TC interrupt (NVIC Prio 2)
    TIM8->CR1  = 0U;
    TIM8->DIER = 0U;
    TIM8->PSC  = 0U;
    TIM8->SR   = 0U;

    DisableDmaStream1();
    DMA2->LIFCR = kStream1ClearAllFlags;

    g_active_dshot = this;
    NVIC_SetPriority(DMA2_Stream1_IRQn, kDShotDmaIrqPriority);
    NVIC_EnableIRQ(DMA2_Stream1_IRQn);

    phase_        = Phase::Idle;
    busy_         = false;
    rx_ready_     = false;
    ever_decoded_ = false;
    latest_rpms_.fill(0U);
    initialized_  = true;

    if (config_.bidirectional)
    {
        Logger::Instance().Info(0U, "dshot: ready (BDShot600 TX+RX, TIM8+DMA2_S1, PC6-9, DISARMED)");
    }
    else
    {
        Logger::Instance().Info(0U, "dshot: ready (DShot600 TX, TIM8+DMA2_S1, PC6-9, DISARMED)");
    }
    return true;
}

bool BitbangDShot::WriteDShotFrames(std::span<const std::uint16_t> frames) noexcept
{
    if (!initialized_ || busy_ || frames.size() < kQuadMotorCount)
    {
        return false;
    }

    // 1. Update only the 2 variable transition slots (37.5% and 75.0%) for each of the 16 bits (MSB first)
    const std::uint16_t f0 = frames[0];
    const std::uint16_t f1 = frames[1];
    const std::uint16_t f2 = frames[2];
    const std::uint16_t f3 = frames[3];

    const std::uint32_t idle0 = pin_idle_bsrr_[0];
    const std::uint32_t idle1 = pin_idle_bsrr_[1];
    const std::uint32_t idle2 = pin_idle_bsrr_[2];
    const std::uint32_t idle3 = pin_idle_bsrr_[3];

    for (std::size_t b = 0U; b < kDShotBits; ++b)
    {
        const std::uint16_t mask = static_cast<std::uint16_t>(1U << (15U - b));
        std::uint32_t zero_idle  = 0U;
        std::uint32_t one_idle   = 0U;

        if ((f0 & mask) != 0U) { one_idle |= idle0; } else { zero_idle |= idle0; }
        if ((f1 & mask) != 0U) { one_idle |= idle1; } else { zero_idle |= idle1; }
        if ((f2 & mask) != 0U) { one_idle |= idle2; } else { zero_idle |= idle2; }
        if ((f3 & mask) != 0U) { one_idle |= idle3; } else { zero_idle |= idle3; }

        const std::size_t base   = b * kTxSlotsPerBit;
        tx_bsrr_buf_[base + 3U]  = zero_idle;
        tx_bsrr_buf_[base + 6U]  = one_idle;
    }

    busy_     = true;
    rx_ready_ = false;
    phase_    = Phase::Tx;

    // 2. Prepare TIM8 at 4.8 MHz (load shadow ARR cleanly with UDE disabled so no spurious DMA request latches)
    TIM8->CR1  = 0U;
    TIM8->DIER = 0U;
    TIM8->PSC  = 0U;
    TIM8->ARR  = tx_arr_;
    TIM8->EGR  = TIM_EGR_UG;
    TIM8->SR   = 0U;
    TIM8->CNT  = tx_arr_ - 1U; // Fire slot 0 immediately after CEN

    // 3. Arm DMA2_Stream1 (Channel 7 = TIM8_UP): Memory -> GPIOC->BSRR (32-bit -> 32-bit, High priority)
    DisableDmaStream1();
    DMA2->LIFCR = kStream1ClearAllFlags;

    DMA2_Stream1->PAR  = reinterpret_cast<std::uintptr_t>(&config_.port->BSRR);
    DMA2_Stream1->M0AR = reinterpret_cast<std::uintptr_t>(tx_bsrr_buf_.data());
    DMA2_Stream1->NDTR = static_cast<std::uint32_t>(kTxSlotCount);
    DMA2_Stream1->FCR  = 0U; // Direct mode
    DMA2_Stream1->CR   = (kTim8UpDmaChannel << DMA_SxCR_CHSEL_Pos)
                       | DMA_SxCR_PL_1        // High priority
                       | DMA_SxCR_MSIZE_1     // 32-bit memory
                       | DMA_SxCR_PSIZE_1     // 32-bit peripheral (BSRR)
                       | DMA_SxCR_MINC
                       | DMA_SxCR_DIR_0       // Memory-to-Peripheral
                       | DMA_SxCR_TCIE
                       | DMA_SxCR_TEIE;

    DMA2_Stream1->CR |= DMA_SxCR_EN;
    TIM8->DIER        = TIM_DIER_UDE;
    TIM8->CR1         = TIM_CR1_CEN;
    return true;
}

bool BitbangDShot::ReadMotorRpms(std::span<std::uint32_t> rpms_out) noexcept
{
    if (!initialized_ || !config_.bidirectional || rpms_out.size() < kQuadMotorCount)
    {
        return false;
    }

    if (rx_ready_)
    {
        rx_ready_ = false;

        // Fast single-pass scan across all 4 motor pins simultaneously (2 samples per uint32 load):
        // skips the ~30 us idle-HIGH turnaround preamble and exits immediately if no ESC replied.
        const std::uint16_t all_pins = static_cast<std::uint16_t>(
            pin_masks_[0] | pin_masks_[1] | pin_masks_[2] | pin_masks_[3]);
        const std::uint32_t all_pins32 = (static_cast<std::uint32_t>(all_pins) << 16U) | all_pins;
        const auto* const buf32 = reinterpret_cast<const std::uint32_t*>(rx_idr_buf_.data());
        constexpr std::size_t kWordCount = kRxSampleCount / 2U;

        std::size_t first_edge = kRxSampleCount;
        for (std::size_t w = 0U; w < kWordCount; ++w)
        {
            if ((buf32[w] & all_pins32) != all_pins32)
            {
                first_edge = w * 2U;
                break;
            }
        }

        if (first_edge < kRxSampleCount)
        {
            const std::uint16_t* const slice = rx_idr_buf_.data() + first_edge;
            const std::size_t          rem   = kRxSampleCount - first_edge;
            for (std::size_t i = 0U; i < kQuadMotorCount; ++i)
            {
                std::uint32_t rpm = 0U;
                if (DShotCodec::DecodeOversampledIdrToRpm(
                        slice,
                        rem,
                        pin_masks_[i],
                        kRxOversample,
                        config_.motor_poles,
                        rpm))
                {
                    latest_rpms_[i] = rpm;
                    ever_decoded_   = true;
                }
            }
        }
    }

    if (!ever_decoded_)
    {
        return false;
    }

    for (std::size_t i = 0U; i < kQuadMotorCount; ++i)
    {
        rpms_out[i] = latest_rpms_[i];
    }
    return true;
}

void BitbangDShot::HandleDmaIrq() noexcept
{
    const std::uint32_t lisr = DMA2->LISR;
    if ((lisr & (DMA_LISR_TCIF1 | DMA_LISR_TEIF1)) == 0U)
    {
        return;
    }

    const bool ok = ((lisr & DMA_LISR_TCIF1) != 0U) && ((lisr & DMA_LISR_TEIF1) == 0U);

    // Stop TIM8 & DMA2_Stream1 immediately and clear Stream 1 flags
    TIM8->CR1  = 0U;
    TIM8->DIER = 0U;
    DisableDmaStream1();
    DMA2->LIFCR = kStream1ClearAllFlags;

    GPIO_TypeDef* const port = config_.port;

    if (phase_ == Phase::Tx)
    {
        if (!ok || !config_.bidirectional)
        {
            phase_ = Phase::Idle;
            busy_  = false;
            return;
        }

        // Switch all 4 motor pins to Input (internal pull-ups keep lines HIGH until ESC pulls LOW)
        port->MODER = (port->MODER & ~moder_clear_mask_);
        phase_      = Phase::Rx;

        // Reprogram TIM8 to 6.0 MHz (8x oversampling of 750 kbps GCR eRPM reply)
        TIM8->ARR = rx_arr_;
        TIM8->EGR = TIM_EGR_UG;
        TIM8->SR  = 0U;
        TIM8->CNT = 0U;

        // Arm DMA2_Stream1 (Channel 7 = TIM8_UP): GPIOC->IDR -> rx_idr_buf_ (16-bit -> 16-bit)
        DMA2_Stream1->PAR  = reinterpret_cast<std::uintptr_t>(&port->IDR);
        DMA2_Stream1->M0AR = reinterpret_cast<std::uintptr_t>(rx_idr_buf_.data());
        DMA2_Stream1->NDTR = static_cast<std::uint32_t>(kRxSampleCount);
        DMA2_Stream1->FCR  = 0U;
        DMA2_Stream1->CR   = (kTim8UpDmaChannel << DMA_SxCR_CHSEL_Pos)
                           | DMA_SxCR_PL_1    // High priority
                           | DMA_SxCR_MSIZE_0 // 16-bit memory
                           | DMA_SxCR_PSIZE_0 // 16-bit peripheral (IDR)
                           | DMA_SxCR_MINC    // DIR = 00 (Peripheral-to-Memory)
                           | DMA_SxCR_TCIE
                           | DMA_SxCR_TEIE;

        DMA2_Stream1->CR |= DMA_SxCR_EN;
        TIM8->DIER        = TIM_DIER_UDE;
        TIM8->CR1         = TIM_CR1_CEN;
        return;
    }

    // Completed Bidirectional DShot RX window (or error during RX):
    // Latch idle HIGH first, then restore push-pull Output mode before next 8 kHz frame
    port->BSRR  = all_idle_bsrr_;
    port->MODER = (port->MODER & ~moder_clear_mask_) | moder_output_bits_;

    if (ok && phase_ == Phase::Rx)
    {
        rx_ready_ = true;
    }
    phase_ = Phase::Idle;
    busy_  = false;
}

} // namespace Drone::Hal::Stm32f4

extern "C" void DMA2_Stream1_IRQHandler(void)
{
    if (Drone::Hal::Stm32f4::g_active_dshot != nullptr)
    {
        Drone::Hal::Stm32f4::g_active_dshot->HandleDmaIrq();
    }
}
