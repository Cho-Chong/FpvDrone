#pragma once

#include <cstdint>

namespace Drone
{

class ILed;
class ILogSink;
class ImuManager;

/**
 * Board Support Package (BSP) contract.
 * Implemented once per target flight controller under src/Boards/<BoardName>/.
 */
namespace Board
{

using FastLoopCallback = void (*)();

// Brings up MCU clocks, NVIC priority grouping, and registers board-specific drivers (e.g., DiskIo)
bool InitHardware() noexcept;

std::uint32_t SystemClockHz() noexcept;

ILed& StatusLed() noexcept;

// Board-wired IMU manager (1 IMU on Matek F405-CTR; up to 2 on dual-IMU H7 boards)
ImuManager& Imu() noexcept;

// Priority-fallback log sinks configured for this board (e.g. UART -> SD, or UART -> NOR Flash)
ILogSink* PrimaryLogSink() noexcept;
ILogSink* FallbackLogSink() noexcept;

// Starts the bare-metal hard real-time control loop timer (unmasked by FreeRTOS)
void StartFastLoopTimer(std::uint32_t freq_hz, FastLoopCallback callback) noexcept;

} // namespace Board

} // namespace Drone
