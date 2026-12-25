#pragma once

#include <array>

#include "Control/HealthActions.h"
#include "Control/HealthMonitor.h"
#include "Control/MotorManager.h"
#include "fakes/FakeMotorOutput.h"
#include "sim/QuadPlant.h"
#include "sim/ReferenceRateController.h"

namespace Sim
{

constexpr double kLoopHz = 8000.0;
constexpr double kDt     = 1.0 / kLoopHz;

struct StickCommand
{
    float roll_dps = 0.0f, pitch_dps = 0.0f, yaw_dps = 0.0f;
    float throttle = 0.0f; // 0..1
};

/**
 * Closed-loop 8 kHz harness around the REAL firmware path:
 *    plant gyro -> ReferenceRateController -> MotorManager (arm gate, idle, remap, DShotCodec)
 *               -> FakeMotorOutput (CRC-checked DShot frames) -> plant motors
 * Optional 50 Hz HealthMonitor loop is applied via the shared ApplyHealthVerdict().
 */
class MotorLoopSim
{
public:
    explicit MotorLoopSim(bool bidirectional = false)
        : out(bidirectional), motors(out)
    {
        if (bidirectional)
        {
            out.rpm_provider = [this](std::array<std::uint32_t, 4>& r) {
                for (int i = 0; i < 4; ++i)
                {
                    // Physical pad i drives plant motor wiring[i]; mechanical RPM
                    r[i] = static_cast<std::uint32_t>(plant.MotorRpm(wiring[i]));
                }
                return true;
            };
        }
        (void)motors.Init();
    }

    // One 8 kHz control tick followed by the plant advancing 125 us under the last DShot frames
    void Tick(const StickCommand& cmd)
    {
        const Vec3 g = plant.GyroRads();
        const float gyro[3] = {static_cast<float>(g.x), static_cast<float>(g.y), static_cast<float>(g.z)};
        constexpr float kDpsToRad = 0.01745329252f;
        const float sp[3] = {cmd.roll_dps * kDpsToRad, cmd.pitch_dps * kDpsToRad, cmd.yaw_dps * kDpsToRad};

        std::array<float, 4> u{};
        ctrl.Update(sp, cmd.throttle, gyro, static_cast<float>(kDt), u);
        motors.Update(u);

        std::array<double, 4> cmd_motors{};
        for (int i = 0; i < 4; ++i) { cmd_motors[wiring[i]] = out.Throttle(i); }
        plant.Step(kDt, cmd_motors);

        ++ticks;
        time_s = static_cast<double>(ticks) * kDt;
    }

    void Run(double seconds, const StickCommand& cmd)
    {
        const long n = static_cast<long>(seconds * kLoopHz);
        for (long i = 0; i < n; ++i) { Tick(cmd); }
    }

    // Brings health up to a state that allows arming (50 Hz evaluations for >= warm-up)
    void WarmUpHealthy(Drone::HealthInputs& in, Drone::HealthMonitor& mon)
    {
        for (int i = 0; i < 120; ++i) { StepHealth(in, mon); }
    }

    // One 50 Hz health evaluation (advances virtual ms + fast loop tick counter like the real task)
    Drone::HealthResult StepHealth(Drone::HealthInputs& in, Drone::HealthMonitor& mon, bool apply = true)
    {
        in.now_ms += 20;
        in.fast_loop_ticks += 160;
        in.armed = motors.IsArmed();
        const Drone::HealthResult r = mon.Evaluate(in);
        if (apply) { (void)Drone::ApplyHealthVerdict(motors, r); }
        return r;
    }

    static Drone::HealthInputs HealthyInputs()
    {
        Drone::HealthInputs in;
        in.imu_valid = true;
        in.power_valid = true;
        in.vbat_v = 16.0f;
        in.current_a = 2.0f;
        in.log_sink_ready = true;
        in.rx_link_ok = true;
        in.baro_present = false;
        return in;
    }

    QuadPlant              plant;
    ReferenceRateController ctrl;
    Fakes::FakeMotorOutput out;
    Drone::MotorManager    motors;
    long   ticks   = 0;
    double time_s  = 0.0;

    // Physical harness: ESC pad i (S1..S4) is connected to plant motor wiring[i] (Betaflight M1..M4 numbering).
    // Default = straight-through; tests mis-wire it to exercise MotorManager::SetMotorRemap().
    std::array<int, 4> wiring{0, 1, 2, 3};
};

} // namespace Sim
