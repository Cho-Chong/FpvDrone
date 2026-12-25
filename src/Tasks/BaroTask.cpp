#include "Tasks/BaroTask.h"

#include "FreeRTOS.h"
#include "task.h"

#include "Boards/Board.h"
#include "Sensors/BaroManager.h"

namespace Drone
{

namespace
{
constexpr std::uint16_t kBaroTaskStackWords = 256U;
constexpr TickType_t    kBaroPeriodTicks    = pdMS_TO_TICKS(20); // 50 Hz

void BaroTaskEntry(void*)
{
    BaroManager& baro = Board::Baro();
    TickType_t last_wake = xTaskGetTickCount();

    while (1)
    {
        vTaskDelayUntil(&last_wake, kBaroPeriodTicks);
        baro.Update(static_cast<std::uint32_t>(xTaskGetTickCount()));
    }
}
} // namespace

void StartBaroTask(unsigned int priority) noexcept
{
    xTaskCreate(BaroTaskEntry, "BaroTask", kBaroTaskStackWords, nullptr, static_cast<UBaseType_t>(priority), nullptr);
}

} // namespace Drone
