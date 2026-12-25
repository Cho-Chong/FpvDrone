#include "Tasks/HealthTask.h"

#include <atomic>
#include <cstring>
#include <string_view>

#include "FreeRTOS.h"
#include "task.h"

#include "Boards/Board.h"
#include "Control/FastLoop.h"
#include "Control/HealthActions.h"
#include "Control/HealthMonitor.h"
#include "Control/MotorManager.h"
#include "Interfaces/IPowerSense.h"
#include "Interfaces/ILogSink.h"
#include "Logging/Logger.h"
#include "Sensors/BaroManager.h"
#include "Sensors/RcManager.h"
#include "Utility/SeqLock.h"

namespace Drone
{

namespace
{
constexpr std::uint16_t kHealthTaskStackWords = 384U;
constexpr TickType_t    kHealthPeriodTicks    = pdMS_TO_TICKS(20); // 50 Hz

SeqLock<drone_HealthStatus> g_health_status;
SeqLock<drone_SystemStatus> g_system_status;
std::atomic<bool>          g_arm_allowed{false};

std::uint32_t NowUs() noexcept
{
    return static_cast<std::uint32_t>(xTaskGetTickCount()) * 1000U;
}

// "health: +NAME" (fault set) / "health: -NAME" (fault cleared)
void LogTransition(bool set, std::uint32_t bit_index, bool critical) noexcept
{
    char buf[48];
    std::size_t n = 0U;
    const char* prefix = set ? "health: + " : "health: - ";
    for (const char* p = prefix; *p != '\0'; ++p) { buf[n++] = *p; }
    for (const char* p = HealthFaultName(bit_index); *p != '\0' && n < sizeof(buf) - 1U; ++p) { buf[n++] = *p; }
    buf[n] = '\0';

    Logger& log = Logger::Instance();
    if (set && critical) { log.Error(NowUs(), std::string_view(buf, n)); }
    else if (set)        { log.Warn(NowUs(), std::string_view(buf, n)); }
    else                 { log.Info(NowUs(), std::string_view(buf, n)); }
}

void HealthTaskEntry(void* param)
{
    const auto* log_ctx = static_cast<const LogTaskContext*>(param);

    HealthMonitor monitor;
    MotorManager& motors = Board::Motors();
    const HealthConfig& cfg = monitor.Config();

    // Fail-safe: boot inhibited until the warm-up window passes and every blocking fault is clear
    motors.SetArmInhibit(true);

    TickType_t last_wake = xTaskGetTickCount();
    while (1)
    {
        vTaskDelayUntil(&last_wake, kHealthPeriodTicks);

        // ---- Gather inputs ----
        HealthInputs in;
        in.now_ms = static_cast<std::uint32_t>(xTaskGetTickCount());
        in.armed  = motors.IsArmed();

        FastLoopSnapshot snap{};
        const bool have_snap = GetFastLoopSnapshot(snap);
        in.fast_loop_ticks = have_snap ? snap.tick : 0U;
        in.imu_miss_count  = have_snap ? snap.imu_miss_count : 0U;
        in.loop_overrun_count = have_snap ? snap.loop_overruns : 0U;
        in.imu_valid       = have_snap && snap.imu_ok && snap.imu.valid;
        if (have_snap)
        {
            for (int i = 0; i < 3; ++i)
            {
                in.gyro_rads[i]  = snap.imu.gyro_rads[i];
                in.accel_mps2[i] = snap.imu.accel_mps2[i];
            }
            in.imu_temp_c = snap.imu.temp_c;
        }

        PowerSample pwr = drone_PowerSample_init_zero;
        in.power_valid = Board::PowerSense().ReadSample(pwr) && pwr.valid;
        in.vbat_v      = pwr.vbat_v;
        in.current_a   = pwr.current_a;

        BaroManager& baro = Board::Baro();
        BaroSample bs = drone_BaroSample_init_zero;
        in.baro_present = baro.IsPresent();
        if (in.baro_present && baro.GetLatest(bs))
        {
            in.baro_valid        = bs.valid;
            in.baro_timestamp_ms = bs.timestamp_ms;
        }

        in.log_sink_ready    = (log_ctx != nullptr && log_ctx->active_sink != nullptr && log_ctx->active_sink->IsReady());
        in.log_dropped_total = Logger::Instance().DroppedCount();
        in.rx_link_ok        = Board::Rc().LinkOk(in.now_ms);

        // ---- Evaluate ----
        const HealthResult r = monitor.Evaluate(in);

        for (std::uint32_t i = 0U; i < kFaultCount; ++i)
        {
            const std::uint32_t bit = 1U << i;
            const bool critical = (cfg.disarm_mask & bit) != 0U;
            if ((r.newly_set & bit) != 0U)     { LogTransition(true, i, critical); }
            if ((r.newly_cleared & bit) != 0U) { LogTransition(false, i, critical); }
        }

        g_arm_allowed.store(r.arm_allowed, std::memory_order_release);

        // Publish for the 8 kHz loop's telemetry (edge bits are delivered as text events, not in telemetry)
        HealthResult published = r;
        published.newly_set     = 0U;
        published.newly_cleared = 0U;
        g_health_status.Write(published);

        drone_SystemStatus sys = drone_SystemStatus_init_zero;
        sys.uptime_ms           = in.now_ms;
        sys.fast_loop_ticks     = in.fast_loop_ticks;
        sys.imu_miss_count      = in.imu_miss_count;
        sys.loop_overruns       = in.loop_overrun_count;
        sys.loop_max_us         = (have_snap && snap.cpu_hz >= 1000000U)
                                      ? snap.loop_max_cycles / (snap.cpu_hz / 1000000U) : 0U;
        sys.log_dropped         = in.log_dropped_total;
        sys.log_pending         = static_cast<std::uint32_t>(Logger::Instance().PendingCount());
        sys.log_sink_ready      = in.log_sink_ready;
        sys.free_heap_bytes     = static_cast<std::uint32_t>(xPortGetFreeHeapSize());
        sys.min_free_heap_bytes = static_cast<std::uint32_t>(xPortGetMinimumEverFreeHeapSize());
        sys.rx_link_ok          = in.rx_link_ok;
        g_system_status.Write(sys);

        if (ApplyHealthVerdict(motors, r))
        {
            Logger::Instance().Error(NowUs(), "health: FORCED DISARM (critical fault)");
        }
    }
}
} // namespace

void StartHealthTask(const LogTaskContext& log_ctx, unsigned int priority) noexcept
{
    xTaskCreate(
        HealthTaskEntry,
        "HealthTask",
        kHealthTaskStackWords,
        const_cast<LogTaskContext*>(&log_ctx),
        static_cast<UBaseType_t>(priority),
        nullptr);
}

bool GetHealthStatus(drone_HealthStatus& out) noexcept
{
    return g_health_status.Read(out);
}

bool GetSystemStatus(drone_SystemStatus& out) noexcept
{
    return g_system_status.Read(out);
}

bool RequestArm() noexcept
{
    if (!g_arm_allowed.load(std::memory_order_acquire) || !Board::Motors().SetArmed(true))
    {
        Logger::Instance().Warn(
            static_cast<std::uint32_t>(xTaskGetTickCount()) * 1000U, "health: arm REFUSED (pre-arm check failed)");
        return false;
    }
    Logger::Instance().Info(static_cast<std::uint32_t>(xTaskGetTickCount()) * 1000U, "health: ARMED");
    return true;
}

void RequestDisarm() noexcept
{
    Board::Motors().SetArmed(false);
    Logger::Instance().Info(static_cast<std::uint32_t>(xTaskGetTickCount()) * 1000U, "health: DISARMED");
}

} // namespace Drone
