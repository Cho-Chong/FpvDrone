#include "Hal/Stm32f4/FastLoopTimer.h"

#include "stm32f4xx.h"

namespace Drone::Hal::Stm32f4
{

namespace
{
constexpr std::uint32_t kFastLoopIrqPriority = 2U; // < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5)

FastLoopTimerCallback g_callback = nullptr;

std::uint32_t GetApb1TimerClockHz() noexcept
{
    // RM0090: TIMxCLK = PCLK1 if APB1 prescaler == 1, else 2 * PCLK1
    const std::uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    if (ppre1 <= 4U)
    {
        return SystemCoreClock;
    }
    return SystemCoreClock >> (ppre1 - 4U);
}
} // namespace

void StartFastLoopTimerTim7(std::uint32_t freq_hz, FastLoopTimerCallback callback) noexcept
{
    if (freq_hz == 0U || callback == nullptr)
    {
        return;
    }

    g_callback = callback;

    RCC->APB1ENR |= RCC_APB1ENR_TIM7EN;
    (void)RCC->APB1ENR;

    TIM7->CR1  = 0U;
    TIM7->PSC  = 0U;
    TIM7->ARR  = (GetApb1TimerClockHz() / freq_hz) - 1U;
    TIM7->CNT  = 0U;
    TIM7->EGR  = TIM_EGR_UG;   // Load PSC/ARR shadow registers immediately
    TIM7->SR   = 0U;           // Clear UIF triggered by UG
    TIM7->DIER = TIM_DIER_UIE; // Enable update interrupt

    NVIC_SetPriority(TIM7_IRQn, kFastLoopIrqPriority);
    NVIC_EnableIRQ(TIM7_IRQn);

    TIM7->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
}

} // namespace Drone::Hal::Stm32f4

extern "C" void TIM7_IRQHandler(void)
{
    if ((TIM7->SR & TIM_SR_UIF) == 0U)
    {
        return;
    }
    TIM7->SR = 0U;

    if (Drone::Hal::Stm32f4::g_callback != nullptr)
    {
        Drone::Hal::Stm32f4::g_callback();
    }
}
