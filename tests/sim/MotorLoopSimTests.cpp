#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include "TestFramework.h"
#include "sim/MotorLoopSim.h"

using namespace Sim;
using Drone::HealthInputs;
using Drone::HealthMonitor;

namespace
{
constexpr double kRad2Deg = 57.29577951308232;

// Arms through the real safety path: healthy inputs -> HealthMonitor -> ApplyHealthVerdict -> SetArmed
void ArmViaHealth(MotorLoopSim& sim, HealthInputs& in, HealthMonitor& mon)
{
    sim.WarmUpHealthy(in, mon);
    CHECK(!sim.motors.IsArmInhibited());
    CHECK(sim.motors.SetArmed(true));
}

// Climb away from the ground so rate responses are measured in free flight
void TakeOff(MotorLoopSim& sim, HealthInputs& in, HealthMonitor& mon, float throttle = 0.5f)
{
    StickCommand c;
    c.throttle = throttle;
    for (int i = 0; i < 40; ++i) // 0.25 s in 50 Hz health slices
    {
        sim.Run(0.02, c);
        (void)sim.StepHealth(in, mon);
    }
    CHECK(!sim.plant.OnGround());
}
} // namespace

TEST(MotorLoopSim, DisarmedStaysOnGroundEvenAtFullStick)
{
    MotorLoopSim sim;
    sim.Run(1.0, StickCommand{0, 0, 0, 1.0f});
    for (int i = 0; i < 4; ++i)
    {
        CHECK_EQ(sim.out.Value(i), 0U);
        CHECK_NEAR(sim.plant.Speed(i), 0.0, 1e-9);
    }
    CHECK(sim.plant.OnGround());
    CHECK_EQ(sim.out.crc_errors, 0);
    CHECK(sim.out.frames_written >= 7990);
}

TEST(MotorLoopSim, ArmRefusedWhileHealthIsBad)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    in.vbat_v = 0.3f; // USB-powered bench, no flight battery
    sim.WarmUpHealthy(in, mon);
    CHECK(sim.motors.IsArmInhibited());
    CHECK(!sim.motors.SetArmed(true));
    sim.Run(0.5, StickCommand{0, 0, 0, 1.0f});
    CHECK(sim.plant.OnGround());
    CHECK_EQ(sim.out.Value(0), 0U);
}

TEST(MotorLoopSim, ArmedIdleSpinsMotorsButDoesNotLiftOff)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    sim.Run(0.5, StickCommand{});
    for (int i = 0; i < 4; ++i) { CHECK_NEAR(sim.plant.Speed(i), 0.045, 0.005); }
    CHECK(sim.plant.OnGround());
    CHECK(sim.plant.AltitudeM() == 0.0);
}

TEST(MotorLoopSim, ThrottleClimbsAndStaysLevelWithZeroRateSetpoints)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon, 0.6f);
    CHECK(sim.plant.AltitudeM() > 0.5);
    CHECK(sim.plant.ClimbRateMps() > 1.0);
    CHECK_NEAR(sim.plant.RollRad() * kRad2Deg, 0.0, 0.5);
    CHECK_NEAR(sim.plant.PitchRad() * kRad2Deg, 0.0, 0.5);
    CHECK_NEAR(sim.plant.YawRad() * kRad2Deg, 0.0, 0.5);
}

TEST(MotorLoopSim, AccelerometerReadsGravityAtRestAndThrustInFlight)
{
    MotorLoopSim sim;
    const Vec3 a = sim.plant.AccelMps2();
    CHECK_NEAR(a.x, 0.0, 1e-9);
    CHECK_NEAR(a.y, 0.0, 1e-9);
    CHECK_NEAR(a.z, -9.80665, 1e-6); // matches the IMU FRD convention used by HealthMonitor tilt check

    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon, 0.6f);
    const Vec3 f = sim.plant.AccelMps2();
    CHECK(f.z < -12.0); // specific force = thrust / mass, pointing up (-z)
}

TEST(MotorLoopSim, RollRateStepIsTrackedWithCorrectSign)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon);

    sim.Run(0.20, StickCommand{100.0f, 0, 0, 0.5f});
    const Vec3 g = sim.plant.GyroRads();
    CHECK_NEAR(g.x * kRad2Deg, 100.0, 10.0);
    CHECK(std::fabs(g.y * kRad2Deg) < 8.0);
    CHECK(std::fabs(g.z * kRad2Deg) < 8.0);
    CHECK(sim.plant.RollRad() > 0.2); // right-wing-down is positive roll
}

TEST(MotorLoopSim, PitchRateStepIsTrackedWithCorrectSign)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon);

    sim.Run(0.20, StickCommand{0, 100.0f, 0, 0.5f});
    const Vec3 g = sim.plant.GyroRads();
    CHECK_NEAR(g.y * kRad2Deg, 100.0, 10.0);
    CHECK(std::fabs(g.x * kRad2Deg) < 8.0);
    CHECK(sim.plant.PitchRad() > 0.2); // nose-up positive
}

TEST(MotorLoopSim, YawRateStepIsTrackedWithCorrectSign)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon);

    sim.Run(0.30, StickCommand{0, 0, 60.0f, 0.5f});
    const Vec3 g = sim.plant.GyroRads();
    CHECK_NEAR(g.z * kRad2Deg, 60.0, 8.0);
    CHECK(std::fabs(g.x * kRad2Deg) < 5.0);
    CHECK(std::fabs(g.y * kRad2Deg) < 5.0);
    CHECK(sim.plant.YawRad() > 0.1);
}

TEST(MotorLoopSim, RateLoopRecoversAfterStickRelease)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon);
    sim.Run(0.2, StickCommand{150.0f, 0, 0, 0.5f});
    sim.Run(0.3, StickCommand{0, 0, 0, 0.5f});
    CHECK(std::fabs(sim.plant.GyroRads().x * kRad2Deg) < 5.0); // rate returns to zero (angle holds: rate mode)
}

TEST(MotorLoopSim, ManualDisarmCutsThrustWithinOneTick)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon, 0.7f);

    CHECK(sim.motors.SetArmed(false));
    sim.Tick(StickCommand{0, 0, 0, 0.7f});
    for (int i = 0; i < 4; ++i) { CHECK_EQ(sim.out.Value(i), 0U); }

    const double peak = sim.plant.AltitudeM();
    sim.Run(0.5, StickCommand{0, 0, 0, 0.7f});
    CHECK(sim.plant.AltitudeM() > peak - 0.01); // momentum carries it up a little further...
    CHECK(sim.plant.TotalThrustN() < 0.05);     // with thrust fully spun down
    sim.Run(12.0, StickCommand{0, 0, 0, 0.7f});
    CHECK(sim.plant.OnGround());                // ...then it falls back to the ground
}

TEST(MotorLoopSim, ImuLossInFlightForcesDisarmWithinHalfSecond)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon);

    in.imu_valid = false; // gyro stream dies
    double t_fail = sim.time_s, t_disarm = -1.0;
    for (int slice = 0; slice < 50 && t_disarm < 0.0; ++slice)
    {
        sim.Run(0.02, StickCommand{0, 0, 0, 0.5f});
        (void)sim.StepHealth(in, mon);
        if (!sim.motors.IsArmed()) { t_disarm = sim.time_s; }
    }
    CHECK(t_disarm > 0.0);
    CHECK(t_disarm - t_fail <= 0.5);
    sim.Tick(StickCommand{0, 0, 0, 0.5f});
    CHECK_EQ(sim.out.Value(0), 0U);
}

TEST(MotorLoopSim, ControlLoopStallForcesDisarm)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon);

    bool disarmed = false;
    for (int i = 0; i < 20 && !disarmed; ++i)
    {
        in.now_ms += 20; // time advances, the 8 kHz tick counter does not
        in.armed = sim.motors.IsArmed();
        (void)Drone::ApplyHealthVerdict(sim.motors, mon.Evaluate(in));
        disarmed = !sim.motors.IsArmed();
    }
    CHECK(disarmed);
}

TEST(MotorLoopSim, RxLossFailsafeTimeline)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon);

    in.rx_link_ok = false;
    const double t0 = sim.time_s;
    double t_disarm = -1.0;
    for (int slice = 0; slice < 200 && t_disarm < 0.0; ++slice)
    {
        sim.Run(0.02, StickCommand{0, 0, 0, 0.5f});
        (void)sim.StepHealth(in, mon);
        if (!sim.motors.IsArmed()) { t_disarm = sim.time_s; }
    }
    CHECK(t_disarm > 0.0);
    CHECK(t_disarm - t0 >= 1.4); // rides out dropouts shorter than rx_lost_disarm_ms (1.5 s)
    CHECK(t_disarm - t0 <= 1.9);
}

TEST(MotorLoopSim, ShortRxDropoutKeepsFlying)
{
    MotorLoopSim sim;
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon);

    in.rx_link_ok = false;
    for (int s = 0; s < 25; ++s) { sim.Run(0.02, StickCommand{0, 0, 0, 0.5f}); (void)sim.StepHealth(in, mon); } // 0.5 s
    in.rx_link_ok = true;
    for (int s = 0; s < 100; ++s) { sim.Run(0.02, StickCommand{0, 0, 0, 0.5f}); (void)sim.StepHealth(in, mon); }
    CHECK(sim.motors.IsArmed());
}

namespace
{
struct RollStepResult { double gx, cross, roll; };

RollStepResult RollStepWith(const std::array<int, 4>& wiring, const std::array<std::uint8_t, 4>& remap)
{
    MotorLoopSim sim;
    sim.wiring = wiring;
    sim.motors.SetMotorRemap(remap);
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    sim.Run(0.3, StickCommand{0, 0, 0, 0.6f});
    sim.Run(0.2, StickCommand{100.0f, 0, 0, 0.5f});
    const Vec3 g = sim.plant.GyroRads();
    return {g.x * kRad2Deg, std::max(std::fabs(g.y), std::fabs(g.z)) * kRad2Deg, sim.plant.RollRad()};
}
} // namespace

TEST(MotorLoopSim, MiswiredEscsFailWithoutRemapAndWorkWithIt)
{
    // Harness error: left/right motors swapped (e.g. flashed/wired for the mirrored layout) => roll feedback inverts
    const std::array<int, 4> miswired{2, 3, 0, 1};

    const RollStepResult good = RollStepWith({0, 1, 2, 3}, {0, 1, 2, 3});
    CHECK_NEAR(good.gx, 100.0, 10.0);
    CHECK(good.cross < 8.0);

    const RollStepResult bad = RollStepWith(miswired, {0, 1, 2, 3}); // wiring error, no remap configured
    CHECK(std::fabs(bad.gx - 100.0) > 20.0 || bad.cross > 20.0 || std::fabs(bad.roll) > 3.0); // diverges

    const RollStepResult fixed = RollStepWith(miswired, {2, 3, 0, 1}); // SetMotorRemap compensates the harness
    CHECK_NEAR(fixed.gx, 100.0, 10.0);
    CHECK(fixed.cross < 8.0);
}

TEST(MotorLoopSim, BidirectionalRpmTelemetryFollowsThePlant)
{
    MotorLoopSim sim(true);
    HealthMonitor mon;
    HealthInputs in = MotorLoopSim::HealthyInputs();
    ArmViaHealth(sim, in, mon);
    TakeOff(sim, in, mon);
    sim.Run(0.5, StickCommand{0, 0, 0, 0.5f});

    CHECK(sim.motors.HasValidRpms());
    for (int i = 0; i < 4; ++i)
    {
        CHECK_NEAR(sim.motors.LatestMotorRpms()[i], sim.plant.MotorRpm(i), sim.plant.MotorRpm(i) * 0.02 + 50);
    }
    CHECK_EQ(sim.out.crc_errors, 0);

    drone_MotorTelemetry mt = drone_MotorTelemetry_init_zero;
    sim.motors.FillTelemetry(mt);
    CHECK(mt.rpm_valid);
    CHECK(mt.bidirectional);
    CHECK(mt.armed);
    CHECK(mt.rpm[0] > 5000U);
    CHECK(mt.dshot_value[0] > 500U);
}

TEST(MotorLoopSim, EveryFrameOnTheWireHasAValidCrc)
{
    for (bool bidir : {false, true})
    {
        MotorLoopSim sim(bidir);
        HealthMonitor mon;
        HealthInputs in = MotorLoopSim::HealthyInputs();
        ArmViaHealth(sim, in, mon);
        TakeOff(sim, in, mon);
        sim.Run(0.5, StickCommand{120.0f, -80.0f, 40.0f, 0.55f});
        CHECK_EQ(sim.out.crc_errors, 0);
        CHECK(sim.out.frames_written > 4000);
    }
}
