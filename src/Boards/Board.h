#pragma once

#include <cstdint>

namespace Drone
{

class ILed;
class ILogSink;
class IPowerSense;
class ImuManager;
class BaroManager;
class RcManager;
class MotorManager;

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

// Board-wired RC receiver (SBUS today; CRSF/ELRS by swapping the parser in the BSP)
RcManager& Rc() noexcept;

// Board-wired barometer manager (BMP280 on Matek F405-CTR; DPS310/BMP388 on other boards)
BaroManager& Baro() noexcept;

// Board-wired onboard power & analog RSSI sensor (VBAT, Current, RSSI)
IPowerSense& PowerSense() noexcept;

// Board-wired quadcopter motor manager (boots strictly DISARMED, sending DShot 0)
MotorManager& Motors() noexcept;

// Priority-fallback log sinks configured for this board (e.g. UART -> SD, or UART -> NOR Flash)
ILogSink* PrimaryLogSink() noexcept;
ILogSink* FallbackLogSink() noexcept;

// Starts the bare-metal hard real-time control loop trigger (IMU DRDY EXTI, unmasked by FreeRTOS)
void StartFastLoopTrigger(FastLoopCallback callback) noexcept;

} // namespace Board

} // namespace Drone
