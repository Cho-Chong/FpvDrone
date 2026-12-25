#include "Platform/PlatformTime.h"

#include "FreeRTOS.h"
#include "task.h"

#include "Boards/Board.h"

namespace Drone::Platform
{

std::uint32_t NowUs() noexcept
{
    return (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
               ? static_cast<std::uint32_t>(xTaskGetTickCount()) * 1000U
               : 0U;
}

void DelayMs(std::uint32_t ms) noexcept
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        vTaskDelay(pdMS_TO_TICKS(ms));
        return;
    }

    // Pre-scheduler conservative busy-wait calibrated from SystemClockHz (~4 cycles/iter)
    const std::uint32_t iters_per_ms = Board::SystemClockHz() / 4000U;
    for (std::uint32_t m = 0U; m < ms; ++m)
    {
        for (std::uint32_t i = 0U; i < iters_per_ms; ++i)
        {
            asm volatile("nop");
        }
    }
}

} // namespace Drone::Platform
