#pragma once

#include <cstdint>

#include "Tasks/LogTask.h"
#include "log.pb.h"

namespace Drone
{

// 50 Hz FreeRTOS task: gathers sensor/power/loop state -> HealthMonitor -> arm inhibit + force-disarm.
void StartHealthTask(const LogTaskContext& log_ctx, unsigned int priority = 3U) noexcept;

// Latest debounced health verdict / resource status (wait-free; safe from the 8 kHz ISR).
// Both return false until the first evaluation has been published.
bool GetHealthStatus(drone_HealthStatus& out) noexcept;
bool GetSystemStatus(drone_SystemStatus& out) noexcept;

// Arming entry points for the (user-owned) arming state machine. Never arm Motors() directly.
//  RequestArm(): arms only if the monitor currently allows it; returns false (and logs why) otherwise.
bool RequestArm() noexcept;
void RequestDisarm() noexcept;

} // namespace Drone
