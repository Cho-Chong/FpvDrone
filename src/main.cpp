#include "FreeRTOS.h"
#include "task.h"

#include "Boards/Board.h"
#include "Control/FastLoop.h"
#include "Control/MotorManager.h"
#include "Interfaces/IPowerSense.h"
#include "Logging/Logger.h"
#include "Sensors/BaroManager.h"
#include "Sensors/RcManager.h"
#include "Sensors/ImuManager.h"
#include "Tasks/BaroTask.h"
#include "Tasks/BlinkTask.h"
#include "Tasks/HealthTask.h"
#include "Tasks/RcTask.h"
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

    // 4. Initialize board sensors (IMU + ADC power sensing) before starting the 8 kHz loop
    if (!Drone::Board::Imu().InitAll())
    {
        Drone::Logger::Instance().Error(0U, "boot: IMU init failed");
    }
    if (!Drone::Board::Baro().Init())
    {
        Drone::Logger::Instance().Warn(0U, "boot: barometer init failed (continuing without baro)");
    }
    if (!Drone::Board::Rc().Init())
    {
        Drone::Logger::Instance().Error(0U, "boot: RC receiver init failed (arming blocked: no link)");
    }
    if (!Drone::Board::PowerSense().Init())
    {
        Drone::Logger::Instance().Error(0U, "boot: power sense init failed");
    }
    if (!Drone::Board::Motors().Init())
    {
        Drone::Logger::Instance().Error(0U, "boot: motor output init failed");
    }

    // Sensor-rate and safety tasks (priority above Log/Blink so arming checks never starve)
    Drone::StartBaroTask(2U);
    Drone::StartRcTask(4U);
    Drone::StartHealthTask(g_log_ctx, 3U);

    // 5. Hard Real-Time Bare-Metal Domain (8 kHz control loop, unmasked by FreeRTOS)
    Drone::InitFastLoop8kHz();

    vTaskStartScheduler();

    // Should never reach here unless FreeRTOS heap is insufficient
    while (1)
    {
    }
}
