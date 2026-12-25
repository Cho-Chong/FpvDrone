#include "Control/FastLoop.h"

#include <array>

#include "stm32f4xx.h"

#include "Boards/Board.h"
#include "Control/MotorManager.h"
#include "Interfaces/IBarometer.h"
#include "Interfaces/IImu.h"
#include "Interfaces/IPowerSense.h"
#include "Logging/Logger.h"
#include "Sensors/BaroManager.h"
#include "Sensors/ImuManager.h"
#include "Sensors/RcManager.h"
#include "Tasks/HealthTask.h"
#include "Utility/SeqLock.h"

namespace Drone
{

namespace
{
constexpr std::uint32_t kFastLoopHz        = 8000U;
constexpr std::uint32_t kFastLoopPeriodUs  = 1000000U / kFastLoopHz; // 125 us
constexpr std::uint32_t kTelemLogDivider   = 80U;                    // 8000 / 80 = 100 Hz telemetry logging
constexpr std::uint32_t kSystemLogDivider  = 800U;                   // 10 Hz system/resource status
constexpr std::uint32_t kBaroPollDivider   = 160U;                   // 8000 / 160 = 50 Hz (matches BaroTask rate)
constexpr std::uint32_t kRcPollDivider     = 16U;                    // 8000 / 16 = 500 Hz (stick commands for the rate loop)
constexpr std::array<float, MotorManager::kMotorCount> kDisarmedZeroThrottles{0.0f, 0.0f, 0.0f, 0.0f};

volatile std::uint32_t g_fast_loop_ticks = 0U;
std::uint32_t          g_imu_miss_count  = 0U;
std::uint32_t          g_loop_overruns   = 0U;
std::uint32_t          g_loop_max_cycles = 0U;
std::uint32_t          g_loop_budget_cycles = 0U;
SeqLock<FastLoopSnapshot> g_snapshot;

// Latest barometer sample cached for the control loop (refreshed at 50 Hz from the lock-free slot)
BaroSample g_baro = drone_BaroSample_init_zero;

// Latest validated RC frame & normalized pilot command cached for the control loop (refreshed at 500 Hz)
RcFrame   g_rc       = drone_RcSample_init_zero;
RcCommand g_rc_cmd   = {};
bool      g_rc_valid = false;

// Runs in hard real-time ISR context (unmasked by FreeRTOS):
// IMPORTANT: Never call any FreeRTOS API (*FromISR or otherwise) here!
void FastLoopTick()
{
    const std::uint32_t cyc_start = DWT->CYCCNT;

    const std::uint32_t tick = g_fast_loop_ticks;
    g_fast_loop_ticks = tick + 1U;

    const std::uint32_t ts_us = tick * kFastLoopPeriodUs;
    ImuManager& imu = Board::Imu();

    // 1. Grab the latest normalized FRD sample from ImuManager (completed from previous tick's DMA)
    ImuSample sample = drone_ImuSample_init_zero;
    const bool has_sample = imu.GetSample(sample);

    // 2. Kick off the next async SPI1 DMA burst immediately (completes in ~11.4 us via DMA2_Stream2)
    imu.StartAllDmaReads();

    if (has_sample)
    {
        sample.timestamp_us = ts_us;
    }
    else
    {
        ++g_imu_miss_count;
    }

    // 3. Refresh cached barometer (50 Hz) and RC sticks (500 Hz) from their lock-free slots
    if ((tick % kBaroPollDivider) == 0U)
    {
        BaroSample b = drone_BaroSample_init_zero;
        if (Board::Baro().GetLatest(b))
        {
            g_baro = b;
        }
    }
    if ((tick % kRcPollDivider) == 0U)
    {
        RcManager& rc = Board::Rc();
        g_rc_valid = rc.GetLatest(g_rc);
        (void)rc.GetCommand(g_rc_cmd);
    }

    // 4. Flight control + motor output (8 kHz):
    //    Inputs ready for user-owned PID/mixer: sample (IMU FRD), g_baro (altitude/climb), g_rc_cmd (sticks/throttle).
    //    Motors stay strictly DISARMED (DShot 0) until armed through HealthTask::RequestArm().
    (void)g_rc_cmd;
    MotorManager& motors = Board::Motors();
    motors.Update(kDisarmedZeroThrottles);

    // 5. Log telemetry at 100 Hz — ALWAYS logs even when sensors are invalid or health has faults
    //    so post-flight logs capture sensor dropouts, USB bench power, baro failures, and RC failsafe.
    if ((tick % kTelemLogDivider) == 0U)
    {
        PowerSample pwr = drone_PowerSample_init_zero;
        const bool has_pwr = Board::PowerSense().ReadSample(pwr);
        pwr.valid = has_pwr;

        drone_HealthStatus health = drone_HealthStatus_init_zero;
        const bool has_health = GetHealthStatus(health);
        const bool any_unhealthy = !has_sample || !has_pwr || !g_baro.valid || !g_rc_valid
                                   || g_rc.failsafe || !has_health || (health.active_faults != 0U);
        const bool with_system = ((tick % kSystemLogDivider) == 0U) || any_unhealthy;

        Logger::Instance().EmplaceTelemetry(ts_us, [&](drone_TelemetryFrame& telem) {
            // IMU: always emit with explicit valid flag (false if sample missed/unhealthy)
            telem.has_imu   = true;
            telem.imu       = sample;
            telem.imu.valid = has_sample && sample.valid;

            // Power: always emit so power.valid=false and raw ADC counts are visible
            telem.has_power = true;
            telem.power     = pwr;
            if (has_pwr && pwr.vbat_v > 0.0f)
            {
                telem.vbat_mv = static_cast<std::uint32_t>(pwr.vbat_v * 1000.0f); // legacy field (older viewers)
            }

            // Motors: always emit DShot values, RPM validity, and armed state
            telem.has_motors = true;
            motors.FillTelemetry(telem.motors);

            // Barometer: always emit so baro.valid=false is captured if absent/failed
            telem.has_baro = true;
            telem.baro     = g_baro;

            // RC: always emit; if no valid frame yet, explicitly flag failsafe=true
            telem.has_rc = true;
            if (g_rc_valid)
            {
                telem.rc = g_rc;
            }
            else
            {
                telem.rc          = drone_RcSample_init_zero;
                telem.rc.failsafe = true;
            }

            // Health: always emit (zeroed with arm_allowed=false before first HealthTask tick)
            telem.has_health = true;
            telem.health     = health;

            // System diagnostics: 10 Hz normally, or every 100 Hz tick whenever anything is unhealthy
            if (with_system)
            {
                telem.has_system = GetSystemStatus(telem.system);
            }
        });
    }

    // 6. Publish loop state for HealthTask (wait-free) incl. execution-time accounting
    const std::uint32_t cycles = DWT->CYCCNT - cyc_start;
    if (cycles > g_loop_max_cycles)
    {
        g_loop_max_cycles = cycles;
    }
    if (cycles > g_loop_budget_cycles)
    {
        ++g_loop_overruns;
    }
    FastLoopSnapshot snap;
    snap.imu             = sample;
    snap.tick            = tick + 1U;
    snap.imu_miss_count  = g_imu_miss_count;
    snap.loop_overruns   = g_loop_overruns;
    snap.loop_max_cycles = g_loop_max_cycles;
    snap.cpu_hz          = SystemCoreClock;
    snap.imu_ok          = has_sample;
    g_snapshot.Write(snap);
}
} // namespace

void InitFastLoop8kHz() noexcept
{
    g_fast_loop_ticks    = 0U;
    g_loop_budget_cycles = SystemCoreClock / kFastLoopHz;

    // Cycle counter for per-tick execution-time accounting (DWT is part of every Cortex-M4)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    Logger::Instance().Info(0U, "fast_loop: arming IMU DRDY EXTI trigger (8 kHz)");
    Board::StartFastLoopTrigger(FastLoopTick);
}

std::uint32_t GetFastLoopTicks() noexcept
{
    return g_fast_loop_ticks;
}

bool GetFastLoopSnapshot(FastLoopSnapshot& out) noexcept
{
    return g_snapshot.Read(out);
}

} // namespace Drone
