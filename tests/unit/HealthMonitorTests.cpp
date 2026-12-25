#include "Control/HealthActions.h"
#include "Control/HealthMonitor.h"
#include "Control/MotorManager.h"
#include "TestFramework.h"
#include "fakes/FakeMotorOutput.h"

using namespace Drone;

namespace
{
HealthInputs Healthy()
{
    HealthInputs in;
    in.imu_valid = true;
    in.power_valid = true;
    in.vbat_v = 16.0f;       // 4S
    in.current_a = 3.0f;
    in.log_sink_ready = true;
    in.rx_link_ok = true;
    return in;
}

struct Mon
{
    HealthMonitor m;
    HealthInputs in = Healthy();
    HealthResult last{};

    HealthResult Step(int n = 1)
    {
        for (int i = 0; i < n; ++i)
        {
            in.now_ms += 20;
            in.fast_loop_ticks += 160;
            last = m.Evaluate(in);
        }
        return last;
    }
    void Warm() { Step(110); }
    bool Has(std::uint32_t f) const { return (last.active_faults & f) != 0; }
};
} // namespace

TEST(Health, ArmingBlockedDuringWarmup)
{
    Mon h;
    h.Step(50);
    CHECK(!h.last.arm_allowed);
    CHECK_EQ(h.last.active_faults, 0U);
    h.Step(60);
    CHECK(h.last.arm_allowed);
}

TEST(Health, HealthyQuadCanArmAndHasNoFaults)
{
    Mon h;
    h.Warm();
    CHECK(h.last.arm_allowed);
    CHECK(!h.last.force_disarm);
    CHECK_EQ(h.last.active_faults, 0U);
    CHECK_EQ(h.last.cells, 4U);
}

TEST(Health, NoBatteryBlocksArming)
{
    Mon h;
    h.in.vbat_v = 0.4f; // USB power only
    h.Warm();
    CHECK(h.Has(kFaultBatteryAbsent));
    CHECK(!h.last.arm_allowed);
}

TEST(Health, CellCountDetection)
{
    struct Case { float v; std::uint8_t cells; };
    // < 6 V is treated as "no flight battery" (1S is not a supported pack for these ESCs)
    for (const Case c : {Case{4.2f, 0}, Case{8.4f, 2}, Case{12.6f, 3}, Case{11.1f, 3}, Case{16.8f, 4}, Case{13.2f, 4}})
    {
        Mon h;
        h.in.vbat_v = c.v;
        h.Step(1);
        CHECK_EQ(h.last.cells, c.cells);
    }
}

TEST(Health, FiveCellPackIsOverVoltageForTheEscs)
{
    Mon h;
    h.in.vbat_v = 21.0f; // 5S
    h.Warm();
    CHECK(h.Has(kFaultBatteryOverV));
    CHECK(!h.last.arm_allowed);
}

TEST(Health, LowPackBlocksArmingButDoesNotDisarmInFlight)
{
    Mon h;
    h.in.vbat_v = 14.0f; // 3.5 V/cell < 3.6 arm minimum
    h.Warm();
    CHECK(h.Has(kFaultBatteryLow));
    CHECK(!h.last.arm_allowed);

    Mon f; // in flight, deep discharge: warn/critical flags but NEVER a forced disarm (would drop the quad)
    f.Warm();
    f.in.armed = true;
    f.in.vbat_v = 11.5f; // 2.88 V/cell
    f.Step(10);
    CHECK(f.Has(kFaultBatteryLow));
    CHECK(f.Has(kFaultBatteryCritical));
    CHECK(!f.last.force_disarm);
}

TEST(Health, CellCountIsLockedWhileArmed)
{
    Mon h;
    h.Warm(); // 4S detected at 16 V
    h.in.armed = true;
    h.in.vbat_v = 11.5f; // sag that would otherwise re-detect as 3S
    h.Step(10);
    CHECK_EQ(h.last.cells, 4U);
    CHECK(h.Has(kFaultBatteryCritical)); // 2.88 V/cell on 4S, not a healthy 3.83 V/cell on 3S
}

TEST(Health, SingleGlitchIsDebounced)
{
    Mon h;
    h.Warm();
    h.in.imu_valid = false;
    h.Step(4); // < 5 evaluations (100 ms)
    CHECK(!h.Has(kFaultImuInvalid));
    h.in.imu_valid = true;
    h.Step(2);
    CHECK(!h.Has(kFaultImuInvalid));
}

TEST(Health, ImuLossForcesDisarmAfterDebounce)
{
    Mon h;
    h.Warm();
    h.in.armed = true;
    h.in.imu_valid = false;
    h.Step(5);
    CHECK(h.Has(kFaultImuInvalid));
    CHECK(h.last.force_disarm);
}

TEST(Health, FaultClearsOnlyAfterHysteresis)
{
    Mon h;
    h.Warm();
    h.in.imu_valid = false;
    h.Step(5);
    CHECK(h.Has(kFaultImuInvalid));
    h.in.imu_valid = true;
    h.Step(24);
    CHECK(h.Has(kFaultImuInvalid)); // needs 25 consecutive good evaluations (500 ms)
    h.Step(1);
    CHECK(!h.Has(kFaultImuInvalid));
}

TEST(Health, StalledFastLoopIsDetected)
{
    Mon h;
    h.Warm();
    h.in.armed = true;
    for (int i = 0; i < 6; ++i)
    {
        h.in.now_ms += 20; // time passes, tick counter frozen
        h.last = h.m.Evaluate(h.in);
    }
    CHECK(h.Has(kFaultFastLoopStall));
    CHECK(h.last.force_disarm);
}

TEST(Health, ExcessiveImuMissesFlagInvalid)
{
    Mon h;
    h.Warm();
    for (int i = 0; i < 6; ++i)
    {
        h.in.imu_miss_count += 100; // far above the per-evaluation limit
        h.Step(1);
    }
    CHECK(h.Has(kFaultImuInvalid));
}

TEST(Health, OverCurrentAndOverTempForceDisarm)
{
    Mon a;
    a.Warm();
    a.in.armed = true;
    a.in.current_a = 160.0f;
    a.Step(5);
    CHECK(a.Has(kFaultOverCurrent));
    CHECK(a.last.force_disarm);

    Mon b;
    b.Warm();
    b.in.armed = true;
    b.in.imu_temp_c = 95.0f;
    b.Step(5);
    CHECK(b.Has(kFaultImuOverTemp));
    CHECK(b.last.force_disarm);
}

TEST(Health, MotionAndTiltBlockArmingOnly)
{
    Mon h;
    h.in.gyro_rads[0] = 1.5f; // bench is being carried around
    h.Warm();
    CHECK(h.Has(kFaultImuMotion));
    CHECK(!h.last.arm_allowed);

    Mon t;
    t.in.accel_mps2[0] = -6.3f; // ~40 deg nose-up (FRD)
    t.in.accel_mps2[2] = -7.5f;
    t.Warm();
    CHECK(t.Has(kFaultTiltTooLarge));
    CHECK(!t.last.arm_allowed);

    Mon level;
    level.in.accel_mps2[2] = -9.8f;
    level.Warm();
    CHECK(!level.Has(kFaultTiltTooLarge));
}

TEST(Health, PostureChecksAreIgnoredInFlight)
{
    Mon h;
    h.Warm();
    h.in.armed = true;
    h.in.gyro_rads[0] = 12.0f;     // flips and rolls are normal in flight
    h.in.accel_mps2[2] = +9.8f;    // inverted
    h.Step(20);
    CHECK(!h.Has(kFaultImuMotion));
    CHECK(!h.Has(kFaultTiltTooLarge));
    CHECK(!h.last.force_disarm);
}

TEST(Health, LogSinkDownBlocksArmingButNotFlight)
{
    Mon h;
    h.in.log_sink_ready = false;
    h.Warm();
    CHECK(h.Has(kFaultLogSinkDown));
    CHECK(!h.last.arm_allowed);

    h.in.log_sink_ready = true;
    h.Step(30);
    h.in.armed = true;
    h.in.log_sink_ready = false; // SD pops out mid-flight
    h.Step(10);
    CHECK(h.Has(kFaultLogSinkDown));
    CHECK(!h.last.force_disarm);
}

TEST(Health, RxLossBlocksArmingAndForcesDisarmAfterTimeout)
{
    Mon h;
    h.in.rx_link_ok = false;
    h.Warm();
    CHECK(h.Has(kFaultRxLinkLost));
    CHECK(!h.last.arm_allowed);

    Mon f;
    f.Warm();
    f.in.armed = true;
    f.in.rx_link_ok = false;
    f.Step(50); // 1.0 s: still riding it out
    CHECK(f.Has(kFaultRxLinkLost));
    CHECK(!f.last.force_disarm);
    f.Step(40); // > 1.5 s total
    CHECK(f.Has(kFaultRxFailsafe));
    CHECK(f.last.force_disarm);
}

TEST(Health, BriefRxDropoutDoesNotDisarm)
{
    Mon h;
    h.Warm();
    h.in.armed = true;
    h.in.rx_link_ok = false;
    h.Step(40); // 0.8 s
    h.in.rx_link_ok = true;
    h.Step(60);
    CHECK(!h.Has(kFaultRxFailsafe));
    CHECK(!h.last.force_disarm);
}

TEST(Health, RxNotRequiredWhenDisabled)
{
    HealthConfig cfg;
    cfg.rx_required = false;
    HealthMonitor m(cfg);
    HealthInputs in = Healthy();
    in.rx_link_ok = false;
    HealthResult r{};
    for (int i = 0; i < 120; ++i) { in.now_ms += 20; in.fast_loop_ticks += 160; r = m.Evaluate(in); }
    CHECK(r.arm_allowed);
}

TEST(Health, BaroStaleIsAdvisoryByDefault)
{
    Mon h;
    h.in.baro_present = true;
    h.in.baro_valid = true;
    h.in.baro_timestamp_ms = 0; // never updated => older than 500 ms
    h.Warm();
    CHECK(h.Has(kFaultBaroStale));
    CHECK(h.last.arm_allowed);
}

TEST(Health, LogOverflowIsAdvisory)
{
    Mon h;
    h.Warm();
    for (int i = 0; i < 6; ++i) { h.in.log_dropped_total += 50; h.Step(1); }
    CHECK(h.Has(kFaultLogOverflow));
    CHECK(h.last.arm_allowed);
}

TEST(Health, NewlySetAndClearedAreReportedOnce)
{
    Mon h;
    h.Warm();
    h.in.imu_valid = false;
    int set_events = 0;
    for (int i = 0; i < 8; ++i) { h.Step(1); if (h.last.newly_set & kFaultImuInvalid) { ++set_events; } }
    CHECK_EQ(set_events, 1);
    h.in.imu_valid = true;
    int clear_events = 0;
    for (int i = 0; i < 40; ++i) { h.Step(1); if (h.last.newly_cleared & kFaultImuInvalid) { ++clear_events; } }
    CHECK_EQ(clear_events, 1);
}

TEST(Health, VerdictDrivesMotorManagerGate)
{
    Fakes::FakeMotorOutput out;
    MotorManager mm(out);
    (void)mm.Init();
    Mon h;

    // Unhealthy: inhibit stays set, arming refused
    h.in.vbat_v = 0.0f;
    h.Warm();
    (void)ApplyHealthVerdict(mm, h.last);
    CHECK(mm.IsArmInhibited());
    CHECK(!mm.SetArmed(true));

    // Healthy battery connected: inhibit clears, arming accepted
    h.in.vbat_v = 16.0f;
    h.Step(40);
    CHECK(!ApplyHealthVerdict(mm, h.last));
    CHECK(!mm.IsArmInhibited());
    CHECK(mm.SetArmed(true));

    // Critical fault while armed: verdict forces disarm
    h.in.armed = true;
    h.in.current_a = 200.0f;
    h.Step(6);
    CHECK(ApplyHealthVerdict(mm, h.last));
    CHECK(!mm.IsArmed());
}
