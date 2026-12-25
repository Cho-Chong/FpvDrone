#include "Hal/Stm32f4/SystemClock.h"

#include <cstdint>

#include "stm32f4xx.h"

namespace Drone::Hal::Stm32f4
{

bool InitSystemClock168MHz() noexcept
{
    // 0. Ensure HSI is running, switch SYSCLK to HSI, and disable any active PLL.
    //    (STM32 USB DFU bootloader leaves PLL enabled when jumping via -s 0x08000000,
    //     and RM0090 forbids modifying RCC->PLLCFGR while PLLON == 1.)
    RCC->CR |= RCC_CR_HSION;
    while ((RCC->CR & RCC_CR_HSIRDY) == 0U)
    {
    }

    RCC->CFGR &= ~RCC_CFGR_SW;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_HSI)
    {
    }

    RCC->CR &= ~RCC_CR_PLLON;
    while ((RCC->CR & RCC_CR_PLLRDY) != 0U)
    {
    }

    // 1. Enable PWR clock and select Voltage Regulator Scale 1 (required for >144 MHz)
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_VOS;

    // 2. Enable external 8 MHz HSE crystal and wait for HSERDY
    RCC->CR &= ~RCC_CR_HSEBYP;
    RCC->CR |= RCC_CR_HSEON;
    std::uint32_t timeout = 500000U;
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (timeout-- > 0U))
    {
    }
    if ((RCC->CR & RCC_CR_HSERDY) == 0U)
    {
        SystemCoreClockUpdate();
        return false;
    }

    // 3. Configure Flash: 5 wait states (168 MHz @ 3.3V) + ART Accelerator (ICache, DCache, Prefetch)
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_5WS;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_5WS)
    {
    }

    // 4. Configure AHB/APB prescalers BEFORE switching to 168 MHz PLL:
    //    AHB  = /1 -> 168 MHz (max 168 MHz)
    //    APB1 = /4 ->  42 MHz (max  42 MHz; APB1 timers run at 2x = 84 MHz)
    //    APB2 = /2 ->  84 MHz (max  84 MHz; APB2 timers run at 2x = 168 MHz)
    RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2))
              | RCC_CFGR_HPRE_DIV1
              | RCC_CFGR_PPRE1_DIV4
              | RCC_CFGR_PPRE2_DIV2;

    // 5. Configure Main PLL from 8 MHz HSE (RM0090 7.3.2):
    //    VCO_in  = 8 MHz / PLLM(4)   =   2 MHz (ST recommended 2 MHz for minimum jitter)
    //    VCO_out = 2 MHz * PLLN(168) = 336 MHz
    //    SYSCLK  = 336 MHz / PLLP(2) = 168 MHz (PLLP bits = 00)
    //    USB/RNG = 336 MHz / PLLQ(7) =  48 MHz
    constexpr std::uint32_t kPllM = 4U;
    constexpr std::uint32_t kPllN = 168U;
    constexpr std::uint32_t kPllP = 0U; // 00 = /2
    constexpr std::uint32_t kPllQ = 7U;

    RCC->PLLCFGR = (kPllM << RCC_PLLCFGR_PLLM_Pos)
                 | (kPllN << RCC_PLLCFGR_PLLN_Pos)
                 | (kPllP << RCC_PLLCFGR_PLLP_Pos)
                 | RCC_PLLCFGR_PLLSRC_HSE
                 | (kPllQ << RCC_PLLCFGR_PLLQ_Pos);

    // 6. Enable Main PLL and wait for PLLRDY
    RCC->CR |= RCC_CR_PLLON;
    timeout = 500000U;
    while (((RCC->CR & RCC_CR_PLLRDY) == 0U) && (timeout-- > 0U))
    {
    }
    if ((RCC->CR & RCC_CR_PLLRDY) == 0U)
    {
        SystemCoreClockUpdate();
        return false;
    }

    // 7. Switch SYSCLK to Main PLL and wait for hardware confirmation
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL)
    {
    }

    // 8. Sync CMSIS SystemCoreClock (= 168000000 Hz)
    SystemCoreClockUpdate();
    return true;
}

} // namespace Drone::Hal::Stm32f4
