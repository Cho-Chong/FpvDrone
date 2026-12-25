#pragma once

#include <cstdint>

namespace Drone::Platform
{

/**
 * Thin OS/MCU seam so drivers stay portable and host-testable.
 *  - Firmware:  src/Platform/PlatformFreeRtos.cpp (FreeRTOS tick / busy-wait before scheduler start)
 *  - Host test: tests/fakes/PlatformHost.cpp      (virtual time, no real waiting)
 */
std::uint32_t NowUs() noexcept;           // Monotonic microsecond timestamp for log packets
void          DelayMs(std::uint32_t ms) noexcept;

} // namespace Drone::Platform
