#pragma once

#include <array>
#include <cstdint>

#include "log.pb.h"

namespace Drone
{

/**
 * Safety-critical fault bits. Each fault is debounced (set/clear hysteresis) by HealthMonitor.
 */
enum HealthFault : std::uint32_t
{
    kFaultNone            = 0U,
    kFaultFastLoopStall   = 1U << 0,  // 8 kHz control loop not advancing at the expected rate
    kFaultImuInvalid      = 1U << 1,  // IMU missing/invalid sample or flagged unhealthy
    kFaultImuOverTemp     = 1U << 2,  // IMU die temperature above limit
    kFaultBatteryAbsent   = 1U << 3,  // VBAT < ~6 V (USB-only bench power: ESCs unpowered)
    kFaultBatteryOverV    = 1U << 4,  // Pack above max supported cell count (ESC rated 4S)
    kFaultBatteryLow      = 1U << 5,  // Below per-cell arm / warn threshold
    kFaultBatteryCritical = 1U << 6,  // Below per-cell critical threshold
    kFaultOverCurrent     = 1U << 7,  // Sustained current beyond limit (short / stalled motor)
    kFaultBaroStale       = 1U << 8,  // Barometer not updating
    kFaultLogSinkDown     = 1U << 9,  // No ready log sink (SD missing / failed)
    kFaultLogOverflow     = 1U << 10, // Logger ring buffer dropping packets
    kFaultImuMotion       = 1U << 11, // Vehicle moving while disarmed (arm only when still)
    kFaultTiltTooLarge    = 1U << 12, // Not level enough to arm
    kFaultRxLinkLost      = 1U << 13, // Radio link lost (only enforced if rx_required)
    kFaultRxFailsafe      = 1U << 14, // Radio link lost while ARMED for longer than rx_lost_disarm_ms
    kFaultLoopOverrun     = 1U << 15, // 8 kHz loop iterations exceeded their 125 us budget
    kFaultCount           = 16U,
};

constexpr const char* HealthFaultName(std::uint32_t bit_index) noexcept
{
    constexpr const char* kNames[kFaultCount] = {
        "FASTLOOP_STALL", "IMU_INVALID", "IMU_OVERTEMP", "BATT_ABSENT", "BATT_OVERV",
        "BATT_LOW",       "BATT_CRIT",   "OVERCURRENT",  "BARO_STALE",  "LOG_SINK_DOWN",
        "LOG_OVERFLOW",   "IMU_MOTION",  "TILT",         "RX_LOST",     "RX_FAILSAFE", "LOOP_OVERRUN",
    };
    return (bit_index < kFaultCount) ? kNames[bit_index] : "?";
}

struct HealthConfig
{
    // Faults that block arming (any active => ArmAllowed() == false)
    std::uint32_t prevent_arm_mask =
        kFaultFastLoopStall | kFaultImuInvalid | kFaultImuOverTemp | kFaultBatteryAbsent
        | kFaultBatteryOverV | kFaultBatteryLow | kFaultBatteryCritical | kFaultOverCurrent
        | kFaultLogSinkDown | kFaultImuMotion | kFaultTiltTooLarge | kFaultRxLinkLost | kFaultRxFailsafe;

    // Faults that force a DISARM while armed. Deliberately small: disarming a flying quad drops it,
    // so only conditions where the vehicle is uncontrollable or the hardware is at risk are listed.
    std::uint32_t disarm_mask =
        kFaultFastLoopStall | kFaultImuInvalid | kFaultImuOverTemp | kFaultOverCurrent | kFaultRxFailsafe;

    // Battery (cell count is auto-detected at power-up while disarmed)
    float         min_pack_v_present      = 6.0f;  // below => no flight battery (USB power only)
    std::uint8_t  max_cells               = 4U;    // Spedix GS30 ESC limit (2-4S)
    float         cell_arm_min_v          = 3.60f; // refuse to arm below this per-cell voltage
    float         cell_warn_v             = 3.30f; // in-flight warning
    float         cell_critical_v         = 3.00f; // in-flight critical (logged; disarm optional via disarm_mask)
    float         cell_overvoltage_v      = 4.35f; // per-cell above => wrong cell count / bad sensor

    // Current / thermal
    float         max_current_a           = 150.0f; // 4 x 30 A ESC rating = 120 A, + margin
    float         max_imu_temp_c          = 80.0f;  // MPU-6000 spec max 85 C

    // Arm-time posture checks (disarmed only)
    float         max_arm_gyro_rads       = 0.5f;   // ~29 deg/s
    float         max_arm_tilt_deg        = 25.0f;  // Betaflight small_angle default

    // Timing
    std::uint32_t fast_loop_hz            = 8000U;
    std::uint32_t imu_miss_per_eval_limit = 16U;    // missed IMU ticks tolerated per evaluation period
    std::uint32_t baro_stale_ms           = 500U;
    std::uint32_t log_drops_per_eval_limit = 4U;
    std::uint32_t loop_overruns_per_eval_limit = 0U; // any overrun in an evaluation window is a fault

    // Debounce (evaluation counts; HealthTask runs at 50 Hz => 1 count = 20 ms)
    std::uint8_t  set_after               = 5U;     // 100 ms
    std::uint8_t  clear_after             = 25U;    // 500 ms
    std::uint8_t  warmup_evals            = 100U;   // 2 s: arming blocked until sensors have settled

    // Optional requirements
    bool          rx_required             = true;   // no receiver link => cannot arm
    std::uint32_t rx_lost_disarm_ms       = 1500U;  // armed + link lost this long => forced disarm ("drop" failsafe)
    bool          baro_required_for_arm   = false;
};

/** Snapshot of everything the monitor needs; gathered by HealthTask (or synthesized in unit tests). */
struct HealthInputs
{
    std::uint32_t now_ms             = 0U;
    bool          armed              = false;

    // Control loop / IMU
    std::uint32_t fast_loop_ticks    = 0U;   // cumulative 8 kHz tick counter
    std::uint32_t imu_miss_count     = 0U;   // cumulative missed IMU samples
    std::uint32_t loop_overrun_count = 0U;   // cumulative ticks that exceeded the loop period
    bool          imu_valid          = false;
    float         gyro_rads[3]       = {0.0f, 0.0f, 0.0f};
    float         accel_mps2[3]      = {0.0f, 0.0f, -9.80665f};
    float         imu_temp_c         = 25.0f;

    // Power
    bool          power_valid        = false;
    float         vbat_v             = 0.0f;
    float         current_a          = 0.0f;

    // Barometer
    bool          baro_present       = false;
    bool          baro_valid         = false;
    std::uint32_t baro_timestamp_ms  = 0U;

    // Logging
    bool          log_sink_ready     = false;
    std::uint32_t log_dropped_total  = 0U;

    // Radio
    bool          rx_link_ok         = true;
};

/**
 * Verdict of one evaluation. Reuses the Nanopb-generated drone_HealthStatus so the exact struct the
 * monitor returns is what gets logged (fields: active_faults, newly_set, newly_cleared,
 * arm_allowed, force_disarm (armed && active & disarm_mask), cells).
 */
using HealthResult = drone_HealthStatus;

/**
 * Pure, MCU-free safety evaluator. Call Evaluate() at a fixed rate (50 Hz).
 * No FreeRTOS / HAL dependencies, so it is fully unit-testable on the host.
 */
class HealthMonitor
{
public:
    explicit HealthMonitor(const HealthConfig& cfg = HealthConfig{}) noexcept : cfg_(cfg) {}

    HealthResult Evaluate(const HealthInputs& in) noexcept;

    std::uint32_t ActiveFaults() const noexcept { return active_; }
    const HealthConfig& Config() const noexcept { return cfg_; }
    std::uint8_t DetectedCells() const noexcept { return cells_; }

private:
    std::uint32_t RawFaults(const HealthInputs& in) noexcept;

    HealthConfig  cfg_;
    std::uint32_t active_       = 0U;
    std::uint32_t eval_count_   = 0U;
    std::array<std::uint8_t, kFaultCount> counters_{};

    bool          have_prev_       = false;
    std::uint32_t prev_now_ms_     = 0U;
    std::uint32_t prev_ticks_      = 0U;
    std::uint32_t prev_imu_miss_   = 0U;
    std::uint32_t prev_log_drops_  = 0U;
    std::uint32_t prev_loop_overruns_ = 0U;
    std::uint8_t  cells_           = 0U;
    bool          rx_lost_         = false;
    std::uint32_t rx_lost_since_ms_ = 0U;
};

} // namespace Drone
