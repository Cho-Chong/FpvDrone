#include <array>

#include "Control/MotorManager.h"
#include "TestFramework.h"
#include "fakes/FakeMotorOutput.h"

using namespace Drone;

namespace
{
constexpr std::array<float, 4> kZero{0, 0, 0, 0};

struct Rig
{
    Fakes::FakeMotorOutput out;
    MotorManager mm;
    explicit Rig(bool bidir = false) : out(bidir), mm(out) { (void)mm.Init(); }
    void Arm() { mm.SetArmInhibit(false); CHECK(mm.SetArmed(true)); }
};
} // namespace

TEST(MotorManager, BootsDisarmedAndInhibited)
{
    Rig r;
    CHECK(!r.mm.IsArmed());
    CHECK(r.mm.IsArmInhibited());
    CHECK(!r.mm.SetArmed(true));   // refused until the health monitor clears the inhibit
    CHECK(!r.mm.IsArmed());
}

TEST(MotorManager, DisarmedSendsStopFrames)
{
    Rig r;
    constexpr std::array<float, 4> full{1, 1, 1, 1};
    r.mm.Update(full); // full throttle demanded, but disarmed
    for (std::size_t i = 0; i < 4; ++i) { CHECK_EQ(r.out.Value(i), 0U); }
    CHECK_EQ(r.out.crc_errors, 0);
}

TEST(MotorManager, DisarmedBidirectionalFramesUseInvertedCrc)
{
    Rig r(true);
    r.mm.Update(kZero);
    for (std::size_t i = 0; i < 4; ++i) { CHECK_EQ(r.out.last_frames[i], 0x000F); }
    CHECK_EQ(r.out.crc_errors, 0);
}

TEST(MotorManager, InitDisarmsAndClearsState)
{
    Rig r;
    r.Arm();
    CHECK(r.mm.Init());
    CHECK(!r.mm.IsArmed());
}

TEST(MotorManager, ArmedZeroThrottleIsDigitalIdle)
{
    Rig r;
    r.Arm();
    r.mm.Update(kZero);
    for (std::size_t i = 0; i < 4; ++i) { CHECK_NEAR(r.out.Value(i), 138, 1); } // 48 + 4.5% of 1999
}

TEST(MotorManager, ArmedFullThrottleIs2047)
{
    Rig r;
    r.Arm();
    constexpr std::array<float, 4> full{1, 1, 1, 1};
    r.mm.Update(full);
    for (std::size_t i = 0; i < 4; ++i) { CHECK_EQ(r.out.Value(i), 2047U); }
}

TEST(MotorManager, OutOfRangeCommandsAreClamped)
{
    Rig r;
    r.Arm();
    constexpr std::array<float, 4> wild{-3.0f, 9.0f, 0.0f, 1.0f};
    r.mm.Update(wild);
    CHECK_NEAR(r.out.Value(0), 138, 1); // negative -> 0 -> idle
    CHECK_EQ(r.out.Value(1), 2047U);    // > 1 -> full
}

TEST(MotorManager, ThrottleMappingIsMonotonicAndAboveIdle)
{
    Rig r;
    r.Arm();
    std::uint16_t prev = 0;
    for (int i = 0; i <= 100; ++i)
    {
        const float t = static_cast<float>(i) / 100.0f;
        const std::array<float, 4> cmd{t, t, t, t};
        r.mm.Update(cmd);
        CHECK(r.out.Value(0) >= prev);
        CHECK(r.out.Value(0) >= 48U);
        prev = r.out.Value(0);
    }
}

TEST(MotorManager, DisarmCutsMotorsOnNextUpdate)
{
    Rig r;
    r.Arm();
    constexpr std::array<float, 4> half{0.5f, 0.5f, 0.5f, 0.5f};
    r.mm.Update(half);
    CHECK(r.out.Value(0) > 900U);
    CHECK(r.mm.SetArmed(false));
    r.mm.Update(half);
    for (std::size_t i = 0; i < 4; ++i) { CHECK_EQ(r.out.Value(i), 0U); }
}

TEST(MotorManager, InhibitDoesNotDisarmByItself)
{
    // Inhibit only blocks NEW arming; forcing a disarm is the health verdict's job (ApplyHealthVerdict)
    Rig r;
    r.Arm();
    r.mm.SetArmInhibit(true);
    CHECK(r.mm.IsArmed());
    CHECK(r.mm.SetArmed(false));
    CHECK(!r.mm.SetArmed(true));
}

TEST(MotorManager, RemapRoutesLogicalToPhysicalPads)
{
    Rig r;
    r.mm.SetMotorRemap({2, 0, 3, 1}); // logical 0 -> pad 2, 1 -> 0, 2 -> 3, 3 -> 1
    r.Arm();
    const std::array<float, 4> cmd{0.0f, 0.25f, 0.5f, 1.0f};
    r.mm.Update(cmd);
    CHECK_NEAR(r.out.Throttle(2), r.out.Throttle(2), 0.0);
    CHECK(r.out.Value(2) < r.out.Value(0));  // logical0 (0.0) on pad 2 is lowest
    CHECK(r.out.Value(0) < r.out.Value(3));  // logical1 (0.25) on pad 0 < logical2 (0.5) on pad 3
    CHECK(r.out.Value(3) < r.out.Value(1));  // logical3 (1.0) on pad 1 is highest
    CHECK_EQ(r.out.Value(1), 2047U);
}

TEST(MotorManager, RemapIndexIsBoundsChecked)
{
    Rig r;
    r.mm.SetMotorRemap({200, 201, 202, 203}); // wraps modulo 4, never indexes out of range
    r.Arm();
    constexpr std::array<float, 4> full{1, 1, 1, 1};
    r.mm.Update(full);
    CHECK_EQ(r.out.frames_written, 1);
}

TEST(MotorManager, DigitalIdleIsClamped)
{
    Rig r;
    r.mm.SetDigitalIdlePct(0.9f); // absurd -> clamped to 15%
    r.Arm();
    r.mm.Update(kZero);
    CHECK_NEAR(r.out.Value(0), 48 + 0.15 * 1999, 2);
    r.mm.SetDigitalIdlePct(-1.0f);
    r.mm.Update(kZero);
    CHECK_EQ(r.out.Value(0), 0U); // 0 % idle: armed at zero stick sends DShot 0 (motors stop), by design
}

TEST(MotorManager, DisarmedBeepCommandsAreRepeatedThenStop)
{
    Rig r;
    CHECK(r.mm.QueueDisarmedCommand(DShotCodec::Command::Beep1, 3));
    for (int i = 0; i < 3; ++i)
    {
        r.mm.Update(kZero);
        CHECK_EQ(r.out.Value(0), 1U);
        CHECK(r.out.Telemetry(0)); // ESCs require the telemetry bit on commands
    }
    r.mm.Update(kZero);
    CHECK_EQ(r.out.Value(0), 0U);
    CHECK(!r.out.Telemetry(0));
}

TEST(MotorManager, CommandsRefusedWhileArmed)
{
    Rig r;
    r.Arm();
    CHECK(!r.mm.QueueDisarmedCommand(DShotCodec::Command::Beep3, 5)); // never beep a spinning motor
    CHECK(!r.mm.QueueDisarmedCommand(DShotCodec::Command::Beep3, 0));
}

TEST(MotorManager, ArmingDropsPendingCommands)
{
    Rig r;
    CHECK(r.mm.QueueDisarmedCommand(DShotCodec::Command::Beep2, 50));
    r.Arm();
    r.mm.Update(kZero);
    CHECK(r.out.Value(0) >= 48U); // armed idle, not a beep
    r.mm.SetArmed(false);
    r.mm.Update(kZero);
    CHECK_EQ(r.out.Value(0), 0U); // and the stale command did not resurface
}

TEST(MotorManager, BidirectionalRpmIsRemappedToLogicalOrder)
{
    Rig r(true);
    r.out.rpm_provider = [](std::array<std::uint32_t, 4>& rpm) { rpm = {1000, 2000, 3000, 4000}; return true; };
    r.mm.SetMotorRemap({1, 0, 3, 2});
    CHECK(!r.mm.HasValidRpms());
    r.mm.Update(kZero);
    CHECK(r.mm.HasValidRpms());
    CHECK_EQ(r.mm.LatestMotorRpms()[0], 2000U); // logical 0 lives on pad 1
    CHECK_EQ(r.mm.LatestMotorRpms()[1], 1000U);
    CHECK_EQ(r.mm.LatestMotorRpms()[2], 4000U);
    CHECK_EQ(r.mm.LatestMotorRpms()[3], 3000U);
}

TEST(MotorManager, RpmNotValidUntilEscAnswers)
{
    Rig r(true);
    r.out.rpm_provider = [](std::array<std::uint32_t, 4>&) { return false; }; // no reply on the wire yet
    r.mm.Update(kZero);
    CHECK(!r.mm.HasValidRpms());
}

TEST(MotorManager, UnidirectionalNeverReportsRpm)
{
    Rig r(false);
    r.mm.Update(kZero);
    CHECK(!r.mm.HasValidRpms());
}

TEST(MotorManager, RejectedWriteDoesNotCrash)
{
    Rig r;
    r.out.reject_writes = true; // previous DMA still busy
    r.mm.Update(kZero);
    CHECK_EQ(r.out.rejected, 1);
    CHECK_EQ(r.out.frames_written, 0);
}

TEST(MotorManager, FillTelemetryReusesProtoMessage)
{
    Rig r(true);
    r.out.rpm_provider = [](std::array<std::uint32_t, 4>& rpm) { rpm = {1000, 2000, 3000, 4000}; return true; };
    r.Arm();
    const std::array<float, 4> cmd{0.0f, 0.5f, 1.0f, 0.25f};
    r.mm.Update(cmd);

    drone_MotorTelemetry t = drone_MotorTelemetry_init_zero;
    r.mm.FillTelemetry(t);
    CHECK(t.armed);
    CHECK(t.bidirectional);
    CHECK(t.rpm_valid);
    CHECK_EQ(t.rpm[2], 3000U);
    CHECK_EQ(t.dshot_value[2], 2047U);
    CHECK_NEAR(t.dshot_value[0], 138, 1);

    r.mm.SetArmed(false);
    r.mm.Update(cmd);
    r.mm.FillTelemetry(t);
    CHECK(!t.armed);
    CHECK_EQ(t.dshot_value[2], 0U);
}
