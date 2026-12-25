#include "Control/FastLoop.h"

#include "Boards/Board.h"
#include "Interfaces/IImu.h"
#include "Logging/Logger.h"
#include "Sensors/ImuManager.h"

namespace Drone
{

namespace
{
constexpr std::uint32_t kFastLoopHz       = 8000U;
constexpr std::uint32_t kFastLoopPeriodUs = 1000000U / kFastLoopHz; // 125 us
constexpr std::uint32_t kTelemLogDivider  = 80U;                    // 8000 / 80 = 100 Hz telemetry logging

// SI -> integer telemetry units (millideg/s and milli-g)
constexpr float kRadSToMdps = 57295.7795f;  // (180 / pi) * 1000
constexpr float kMps2ToMg   = 101.9716213f; // 1000 / 9.80665

volatile std::uint32_t g_fast_loop_ticks = 0U;

// Runs in hard real-time ISR context (unmasked by FreeRTOS):
// IMPORTANT: Never call any FreeRTOS API (*FromISR or otherwise) here!
void FastLoopTick()
{
    const std::uint32_t tick = g_fast_loop_ticks;
    g_fast_loop_ticks = tick + 1U;

    const std::uint32_t ts_us = tick * kFastLoopPeriodUs;
    ImuManager& imu = Board::Imu();

    // 1. Grab the latest normalized FRD sample from ImuManager (completed from previous tick's DMA)
    ImuSample sample{};
    const bool has_sample = imu.GetSample(sample);

    // 2. Kick off the next async SPI1 DMA burst immediately (completes in ~11.4 us via DMA2_Stream2)
    imu.StartAllDmaReads();

    if (!has_sample)
    {
        return;
    }

    sample.timestamp_us = ts_us;

    // 3. Log real IMU telemetry into the lock-free Vyukov MPSC ring buffer (decimated to 100 Hz)
    if ((tick % kTelemLogDivider) == 0U)
    {
        Logger::Instance().EmplaceTelemetry(ts_us, [&sample](drone_TelemetryFrame& telem) {
            telem.gyro_mdps[0] = static_cast<std::int32_t>(sample.gyro_rads[0] * kRadSToMdps);
            telem.gyro_mdps[1] = static_cast<std::int32_t>(sample.gyro_rads[1] * kRadSToMdps);
            telem.gyro_mdps[2] = static_cast<std::int32_t>(sample.gyro_rads[2] * kRadSToMdps);
            telem.accel_mg[0]  = static_cast<std::int32_t>(sample.accel_mps2[0] * kMps2ToMg);
            telem.accel_mg[1]  = static_cast<std::int32_t>(sample.accel_mps2[1] * kMps2ToMg);
            telem.accel_mg[2]  = static_cast<std::int32_t>(sample.accel_mps2[2] * kMps2ToMg);
        });
    }
}
} // namespace

void InitFastLoop8kHz() noexcept
{
    g_fast_loop_ticks = 0U;
    Board::StartFastLoopTimer(kFastLoopHz, FastLoopTick);
}

std::uint32_t GetFastLoopTicks() noexcept
{
    return g_fast_loop_ticks;
}

} // namespace Drone
