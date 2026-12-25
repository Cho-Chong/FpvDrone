#include "Tasks/RcTask.h"

#include "FreeRTOS.h"
#include "task.h"

#include "Boards/Board.h"
#include "Sensors/RcManager.h"

namespace Drone
{

namespace
{
constexpr std::uint16_t kRcTaskStackWords = 256U;
constexpr TickType_t    kRcPeriodTicks    = pdMS_TO_TICKS(2); // 500 Hz (>= 2 CRSF frames of headroom in the 256 B ring)

void RcTaskEntry(void*)
{
    RcManager& rc = Board::Rc();
    TickType_t last_wake = xTaskGetTickCount();
    while (1)
    {
        vTaskDelayUntil(&last_wake, kRcPeriodTicks);
        rc.Update(static_cast<std::uint32_t>(xTaskGetTickCount()));
    }
}
} // namespace

void StartRcTask(unsigned int priority) noexcept
{
    xTaskCreate(RcTaskEntry, "RcTask", kRcTaskStackWords, nullptr, static_cast<UBaseType_t>(priority), nullptr);
}

} // namespace Drone
