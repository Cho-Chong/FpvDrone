#pragma once

namespace Drone
{

// 500 Hz FreeRTOS task: Board::Rc().Update() drains the UART DMA ring -> parser -> latest RcFrame
void StartRcTask(unsigned int priority = 4U) noexcept;

} // namespace Drone
