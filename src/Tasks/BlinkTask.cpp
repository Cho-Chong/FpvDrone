#include "Tasks/BlinkTask.h"

#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

#include "Boards/Board.h"
#include "Interfaces/ILed.h"
#include "Interfaces/ILogSink.h"
#include "Logging/Logger.h"
#include "Tasks/LogTask.h"

namespace Drone
{

namespace
{
constexpr uint16_t kBlinkTaskStackWords = 256U;

void BlinkTaskEntry(void* param)
{
    const auto* log_ctx = static_cast<const LogTaskContext*>(param);
    ILed& status_led = Board::StatusLed();

    Logger::Instance().Info(
        static_cast<std::uint32_t>(xTaskGetTickCount()) * 1000U,
        (Board::SystemClockHz() == 168000000U)
            ? "boot: FreeRTOS started (168 MHz)"
            : "boot: FreeRTOS started (HSI fallback)");

    while (1)
    {
        // Visual log-sink status on board LED:
        //   Steady 1 Hz blink (500ms/500ms) = Active log sink mounted & ready
        //   Quick double-blink              = Log sink not ready (no card or init failed)
        const bool sink_ok = (log_ctx != nullptr
                              && log_ctx->active_sink != nullptr
                              && log_ctx->active_sink->IsReady());
        if (sink_ok)
        {
            status_led.Set(true);
            vTaskDelay(pdMS_TO_TICKS(500));
            status_led.Set(false);
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        else
        {
            status_led.Set(true);
            vTaskDelay(pdMS_TO_TICKS(100));
            status_led.Set(false);
            vTaskDelay(pdMS_TO_TICKS(100));
            status_led.Set(true);
            vTaskDelay(pdMS_TO_TICKS(100));
            status_led.Set(false);
            vTaskDelay(pdMS_TO_TICKS(700));
        }
    }
}
} // namespace

void StartBlinkTask(const LogTaskContext& log_ctx, unsigned int priority) noexcept
{
    xTaskCreate(
        BlinkTaskEntry,
        "BlinkTask",
        kBlinkTaskStackWords,
        const_cast<LogTaskContext*>(&log_ctx),
        static_cast<UBaseType_t>(priority),
        nullptr);
}

} // namespace Drone
