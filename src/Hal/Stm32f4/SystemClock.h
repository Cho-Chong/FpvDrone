#pragma once

namespace Drone::Hal::Stm32f4
{

/**
 * Configures an STM32F405RGT6 with an 8 MHz HSE crystal to max rated clocks:
 *   - SYSCLK / HCLK : 168 MHz (AHB /1)
 *   - PCLK1 (APB1)  :  42 MHz (APB1 /4; APB1 timers = 84 MHz)
 *   - PCLK2 (APB2)  :  84 MHz (APB2 /2; APB2 timers = 168 MHz)
 *   - USB/SDIO/RNG  :  48 MHz (PLLQ = 7)
 *   - Flash         :   5 wait states + ART Accelerator (ICache, DCache, Prefetch)
 *   - Power         :   Voltage Regulator Scale 1 (VOS = 1)
 */
bool InitSystemClock168MHz() noexcept;

} // namespace Drone::Hal::Stm32f4
