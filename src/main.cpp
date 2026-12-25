#include "FreeRTOS.h"
#include "task.h"

#include "Boards/Board.h"
#include "Control/FastLoop.h"
#include "Logging/Logger.h"
#include "Sensors/ImuManager.h"
#include "Tasks/BlinkTask.h"
#include "Tasks/LogTask.h"

namespace
{
Drone::LogTaskContext g_log_ctx{};
} // namespace

int main(void)
{
    // 1. Bring up board clocks, NVIC priority grouping, LED, and storage/sensor bindings
    (void)Drone::Board::InitHardware();

    // 2. Wire board-configured log sinks (e.g. USART1 primary -> MicroSD or NOR Flash fallback)
    g_log_ctx.primary_sink  = Drone::Board::PrimaryLogSink();
    g_log_ctx.fallback_sink = Drone::Board::FallbackLogSink();
    g_log_ctx.active_sink   = nullptr;

    // 3. FreeRTOS Task Domain (NVIC Prio 5..15)
    //    StartLogTask() enables Logger::Instance() so boot/IMU init logs are captured immediately.
    Drone::StartLogTask(g_log_ctx, 1U);
    Drone::StartBlinkTask(g_log_ctx, 1U);

    // 4. Initialize board IMU(s) before starting the 8 kHz bare-metal loop
    if (!Drone::Board::Imu().InitAll())
    {
        Drone::Logger::Instance().Error(0U, "boot: IMU init failed");
    }

    // 5. Hard Real-Time Bare-Metal Domain (8 kHz control loop, unmasked by FreeRTOS)
    Drone::InitFastLoop8kHz();

    vTaskStartScheduler();

    // Should never reach here unless FreeRTOS heap is insufficient
    while (1)
    {
    }
}
