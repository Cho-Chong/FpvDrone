#pragma once

#include <cstdint>

namespace Drone::Hal::Stm32f4
{

using FastLoopTimerCallback = void (*)();

/**
 * Bare-metal STM32F4 TIM7 update timer running at NVIC priority 2
 * (strictly above configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5).
 *
 * IMPORTANT: The registered callback runs inside TIM7_IRQHandler and
 * MUST NEVER call any FreeRTOS API (*FromISR or otherwise).
 */
void StartFastLoopTimerTim7(std::uint32_t freq_hz, FastLoopTimerCallback callback) noexcept;

} // namespace Drone::Hal::Stm32f4
