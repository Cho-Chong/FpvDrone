#pragma once

#include <cstdint>

#include "stm32f4xx.h"

namespace Drone::Hal::Stm32f4
{

using ExtiCallback = void (*)();

/**
 * Configures STM32F4 EXTI Line 3 (rising edge, pull-down input) at NVIC Priority 2
 * (strictly above configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5) for IMU DRDY sync.
 *
 * On Matek F405-CTR: port = GPIOC (PC3 = MPU-6000 INT, 8 kHz 50 us active-high pulses).
 *
 * IMPORTANT: The registered callback runs inside EXTI3_IRQHandler and
 * MUST NEVER call any FreeRTOS API (*FromISR or otherwise).
 */
void StartExti3Trigger(GPIO_TypeDef* port, ExtiCallback callback) noexcept;

} // namespace Drone::Hal::Stm32f4
