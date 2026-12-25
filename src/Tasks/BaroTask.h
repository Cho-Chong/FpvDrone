#pragma once

namespace Drone
{

// 50 Hz FreeRTOS task: Board::Baro().Update() -> lock-free latest-sample slot for the control loop
void StartBaroTask(unsigned int priority = 2U) noexcept;

} // namespace Drone
