#pragma once

#include <cstdint>

#include "Interfaces/IImu.h"

namespace Drone
{

/**
 * Board-agnostic 8 kHz hard real-time control loop.
 * Triggered by Board::StartFastLoopTrigger() (unmasked by FreeRTOS; never calls FreeRTOS APIs).
 */
void InitFastLoop8kHz() noexcept;

std::uint32_t GetFastLoopTicks() noexcept;

/**
 * Lock-free snapshot of the control loop's latest state, published every tick for
 * non-real-time consumers (HealthTask, future telemetry/OSD).
 */
struct FastLoopSnapshot
{
    ImuSample     imu = drone_ImuSample_init_zero;
    std::uint32_t tick             = 0U; // Cumulative 8 kHz tick count
    std::uint32_t imu_miss_count   = 0U; // Cumulative ticks where ImuManager had no fresh sample
    std::uint32_t loop_overruns    = 0U; // Cumulative ticks whose execution exceeded the 125 us period
    std::uint32_t loop_max_cycles  = 0U; // Worst-case tick execution time (CPU cycles) since boot
    std::uint32_t cpu_hz           = 0U; // For cycles -> microseconds conversion
    bool          imu_ok           = false;
};

bool GetFastLoopSnapshot(FastLoopSnapshot& out) noexcept;

} // namespace Drone
