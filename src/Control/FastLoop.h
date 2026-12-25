#pragma once

#include <cstdint>

namespace Drone
{

/**
 * Board-agnostic 8 kHz hard real-time control loop.
 * Triggered by Board::StartFastLoopTimer() (unmasked by FreeRTOS; never calls FreeRTOS APIs).
 */
void InitFastLoop8kHz() noexcept;

std::uint32_t GetFastLoopTicks() noexcept;

} // namespace Drone
