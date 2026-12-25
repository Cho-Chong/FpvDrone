#include <cstdint>
#include <vector>

#include "Drivers/CrsfParser.h"
#include "Drivers/SbusParser.h"
#include "Sensors/RcManager.h"
#include "TestFramework.h"
#include "fakes/FakeDevices.h"
#include "fakes/TestLog.h"

using namespace Drone;

namespace
{
std::array<std::uint16_t, 16> Ticks(std::uint16_t us)
{
    std::array<std::uint16_t, 16> t{};
    for (auto& v : t) { v = RcPacking::UsToTicks(us); }
    return t;
}

std::vector<std::uint8_t> SbusFrame(std::uint16_t us, std::uint8_t flags = 0)
{
    std::vector<std::uint8_t> f(25, 0);
    f[0] = 0x0F;
    RcPacking::Pack11x16(Ticks(us), &f[1]);
    f[23] = flags;
    return f;
}

std::vector<std::uint8_t> CrsfRc(std::uint16_t us)
{
    std::vector<std::uint8_t> f(26, 0);
    f[0] = 0xC8; f[1] = 24; f[2] = 0x16;
    RcPacking::Pack11x16(Ticks(us), &f[3]);
    f[25] = CrsfParser::Crc8(&f[2], 23);
    return f;
}

std::vector<std::uint8_t> CrsfStats(std::uint8_t rssi_neg_dbm, std::uint8_t lq)
{
    std::vector<std::uint8_t> f(14, 0);
    f[0] = 0xC8; f[1] = 12; f[2] = 0x14; f[3] = rssi_neg_dbm; f[5] = lq;
    f[13] = CrsfParser::Crc8(&f[2], 11);
    return f;
}

template <typename P>
int Count(P& p, const std::vector<std::uint8_t>& bytes, RcFrame& last, std::uint32_t now = 1)
{
    int n = 0;
    for (auto b : bytes) { if (p.Feed(b, now, last)) { ++n; } }
    return n;
}

std::uint32_t g_lcg = 12345;
std::uint8_t Rand8() { g_lcg = g_lcg * 1664525U + 1013904223U; return static_cast<std::uint8_t>(g_lcg >> 24); }
} // namespace

TEST(RcPacking, RoundTripAll11BitValues)
{
    std::array<std::uint16_t, 16> in{}, out{};
    std::uint8_t buf[22];
    for (int base = 0; base < 2048; base += 16)
    {
        for (int i = 0; i < 16; ++i) { in[i] = static_cast<std::uint16_t>((base + i * 131) & 0x7FF); }
        RcPacking::Pack11x16(in, buf);
        RcPacking::Unpack11x16(buf, out);
        CHECK(in == out);
    }
}

TEST(RcPacking, MicrosecondMapping)
{
    CHECK_EQ(RcPacking::TicksToUs(992), 1500U);
    CHECK_EQ(RcPacking::TicksToUs(172), 988U);
    CHECK_EQ(RcPacking::TicksToUs(1811), 2011U);
    CHECK_NEAR(RcPacking::TicksToUs(RcPacking::UsToTicks(1234)), 1234, 1);
}

TEST(Sbus, DecodesChannelsAndFlags)
{
    SbusParser p;
    RcFrame f;
    CHECK_EQ(Count(p, SbusFrame(1750), f), 1);
    for (auto c : f.channels_us) { CHECK_NEAR(c, 1750, 1); }
    CHECK(!f.failsafe);
    CHECK(!f.frame_lost);

    CHECK_EQ(Count(p, SbusFrame(1500, 0x08), f), 1);
    CHECK(f.failsafe);
    CHECK_EQ(Count(p, SbusFrame(1500, 0x04), f), 1);
    CHECK(f.frame_lost);
    CHECK(!f.failsafe);
}

TEST(Sbus, ResyncsAfterGarbageAndMidFrameStart)
{
    SbusParser p;
    RcFrame f;
    std::vector<std::uint8_t> stream = {0x01, 0x0F, 0x55, 0x0F, 0xAA}; // junk incl. false start bytes
    const auto good = SbusFrame(1300);
    stream.insert(stream.end(), good.begin(), good.end());
    stream.insert(stream.end(), good.begin(), good.end());
    CHECK(Count(p, stream, f) >= 1);
    CHECK_NEAR(f.channels_us[0], 1300, 1);
}

TEST(Sbus, AcceptsSbus2TelemetrySlotEndBytes)
{
    SbusParser p;
    RcFrame f;
    for (std::uint8_t end : {0x04, 0x14, 0x24, 0x34})
    {
        auto fr = SbusFrame(1600);
        fr[24] = end;
        CHECK_EQ(Count(p, fr, f), 1);
    }
}

TEST(Sbus, FuzzNeverCrashesAndRecovers)
{
    SbusParser p;
    RcFrame f;
    for (int i = 0; i < 200000; ++i) { (void)p.Feed(Rand8(), 1, f); }
    int got = 0;
    for (int i = 0; i < 3; ++i) { got += Count(p, SbusFrame(1111), f); }
    CHECK(got >= 2);
    CHECK_NEAR(f.channels_us[5], 1111, 1);
}

TEST(Crsf, DecodesRcAndLinkStats)
{
    CrsfParser p;
    RcFrame f;
    CHECK_EQ(Count(p, CrsfStats(72, 88), f), 0); // link stats frames do not emit RC frames
    CHECK_EQ(Count(p, CrsfRc(1800), f), 1);
    CHECK(f.has_link_stats);
    CHECK_EQ(f.link_quality, 88U);
    CHECK_EQ(f.rssi_dbm, -72);
    for (auto c : f.channels_us) { CHECK_NEAR(c, 1800, 1); }
}

TEST(Crsf, RejectsBadCrcAndResyncs)
{
    CrsfParser p;
    RcFrame f;
    auto bad = CrsfRc(1500);
    bad[8] ^= 0x10;
    CHECK_EQ(Count(p, bad, f), 0);
    CHECK_EQ(Count(p, CrsfRc(1200), f), 1);
    CHECK_NEAR(f.channels_us[0], 1200, 1);
}

TEST(Crsf, IgnoresUnknownFrameTypesAndBadLengths)
{
    CrsfParser p;
    RcFrame f;
    std::vector<std::uint8_t> battery = {0xC8, 10, 0x08, 0, 1, 0, 2, 0, 3, 0, 0};
    battery.back() = CrsfParser::Crc8(&battery[2], 8);
    CHECK_EQ(Count(p, battery, f), 0);
    CHECK_EQ(Count(p, {0xC8, 0xFF, 0xC8, 0x01}, f), 0); // impossible length byte
    CHECK_EQ(Count(p, CrsfRc(1500), f), 1);
}

TEST(Crsf, HandlesByteAtATimeAndBackToBackFrames)
{
    CrsfParser p;
    RcFrame f;
    std::vector<std::uint8_t> s;
    for (int i = 0; i < 5; ++i)
    {
        const auto a = CrsfRc(1000 + 100 * i);
        s.insert(s.end(), a.begin(), a.end());
        const auto b = CrsfStats(60, 99);
        s.insert(s.end(), b.begin(), b.end());
    }
    CHECK_EQ(Count(p, s, f), 5);
    CHECK_NEAR(f.channels_us[0], 1400, 1);
}

TEST(Crsf, FuzzNeverCrashesAndRecovers)
{
    CrsfParser p;
    RcFrame f;
    for (int i = 0; i < 200000; ++i) { (void)p.Feed(Rand8(), 1, f); }
    int got = 0;
    for (int i = 0; i < 3; ++i) { got += Count(p, CrsfRc(1777), f); }
    CHECK(got >= 2);
}

TEST(Crsf, SerialSettings)
{
    const SerialConfig c = CrsfParser{}.RequiredSerial();
    CHECK_EQ(c.baud, 420000U);
    CHECK(!c.inverted);
    CHECK(!c.even_parity);
    const SerialConfig s = SbusParser{}.RequiredSerial();
    CHECK_EQ(s.baud, 100000U);
    CHECK(s.inverted && s.even_parity && s.two_stop_bits);
}

// ---------------- RcManager ----------------

TEST(RcManager, SbusOnInvertedPadWorksEndToEnd)
{
    TestLog::Enable();
    TestLog::Clear();
    Fakes::FakeRxByteSource src(/*inverted_pad=*/true);
    SbusParser parser;
    RcManager rc;
    CHECK(rc.Register(&src, &parser));
    CHECK(rc.Init());
    CHECK_EQ(src.applied.baud, 100000U);
    CHECK(TestLog::Contains(TestLog::Drain(), "rc: ready"));

    // Frame arrives split across two polls
    const auto fr = SbusFrame(1650);
    src.Push({fr.begin(), fr.begin() + 11});
    rc.Update(1000);
    RcFrame out;
    CHECK(!rc.GetLatest(out));
    src.Push({fr.begin() + 11, fr.end()});
    rc.Update(1002);
    CHECK(rc.GetLatest(out));
    CHECK_NEAR(out.channels_us[3], 1650, 1);
    CHECK_EQ(rc.FrameCount(), 1U);
}

TEST(RcManager, PolarityMismatchIsRefusedWithClearLog)
{
    TestLog::Enable();
    TestLog::Clear();
    Fakes::FakeRxByteSource normal_pad(false);
    SbusParser sbus; // needs inverted
    RcManager a;
    CHECK(a.Register(&normal_pad, &sbus));
    CHECK(!a.Init());
    CHECK(!a.IsPresent());
    CHECK_EQ(normal_pad.init_calls, 0);
    CHECK(TestLog::Contains(TestLog::Drain(), "E:rc: parser needs INVERTED"));

    Fakes::FakeRxByteSource inverter_pad(true);
    CrsfParser crsf; // needs normal
    RcManager b;
    CHECK(b.Register(&inverter_pad, &crsf));
    CHECK(!b.Init());
    CHECK(TestLog::Contains(TestLog::Drain(), "hardware inverter"));
}

TEST(RcManager, CrsfOnNormalPad)
{
    TestLog::Enable();
    Fakes::FakeRxByteSource src(false);
    CrsfParser parser;
    RcManager rc;
    CHECK(rc.Register(&src, &parser));
    CHECK(rc.Init());
    CHECK_EQ(src.applied.baud, 420000U);
    src.Push(CrsfRc(1500));
    rc.Update(50);
    RcFrame out;
    CHECK(rc.GetLatest(out));
    CHECK_EQ(out.timestamp_ms, 50U);
}

TEST(RcManager, LinkTimesOutAndRecovers)
{
    TestLog::Enable();
    Fakes::FakeRxByteSource src(true);
    SbusParser parser;
    RcManager rc;
    (void)rc.Register(&src, &parser);
    CHECK(rc.Init());
    CHECK(!rc.LinkOk(0)); // nothing received yet

    src.Push(SbusFrame(1500));
    rc.Update(1000);
    CHECK(rc.LinkOk(1000));
    CHECK(rc.LinkOk(1000 + RcManager::kLinkTimeoutMs));
    CHECK(!rc.LinkOk(1000 + RcManager::kLinkTimeoutMs + 1));

    src.Push(SbusFrame(1500));
    rc.Update(2000);
    CHECK(rc.LinkOk(2010));
}

TEST(RcManager, ReceiverFailsafeFlagDropsLink)
{
    TestLog::Enable();
    Fakes::FakeRxByteSource src(true);
    SbusParser parser;
    RcManager rc;
    (void)rc.Register(&src, &parser);
    CHECK(rc.Init());
    src.Push(SbusFrame(1500, 0x08)); // receiver says failsafe
    rc.Update(10);
    CHECK(!rc.LinkOk(10));
}

TEST(RcManager, DrainsLargeBurstsWithoutLosingFrames)
{
    TestLog::Enable();
    Fakes::FakeRxByteSource src(false);
    CrsfParser parser;
    RcManager rc;
    (void)rc.Register(&src, &parser);
    CHECK(rc.Init());
    for (int i = 0; i < 20; ++i) { src.Push(CrsfRc(1000 + i * 10)); } // 520 bytes queued at once
    rc.Update(5);
    CHECK(rc.FrameCount() >= 19U);    // one call is bounded (8 x 64 B) so a stuck UART can never starve the task
    rc.Update(7);
    CHECK_EQ(rc.FrameCount(), 20U);   // the next poll finishes the backlog, nothing lost
    RcFrame out{};
    CHECK(rc.GetLatest(out));
    CHECK_NEAR(out.channels_us[0], 1190, 1);
}

TEST(RcManager, UnregisteredManagerIsInert)
{
    RcManager rc;
    CHECK(!rc.Init());
    rc.Update(1);
    CHECK(!rc.LinkOk(1));
    RcCommand cmd{};
    CHECK(!rc.GetCommand(cmd));
    CHECK(!cmd.valid);
    CHECK(!rc.Register(nullptr, nullptr));
}

TEST(RcManager, GetCommandNormalizesAxesDeadbandAndArmSwitch)
{
    TestLog::Enable();
    Fakes::FakeRxByteSource src(true);
    SbusParser parser;
    RcManager rc;
    (void)rc.Register(&src, &parser);
    CHECK(rc.Init());

    // Build AETR frame: roll=2000 (+1), pitch=1505 (within 10 us deadband -> 0), throttle=1500 (0.5), yaw=1000 (-1), aux1=1900 (arm)
    std::array<std::uint16_t, 16> ticks{};
    ticks.fill(RcPacking::UsToTicks(1500));
    ticks[0] = RcPacking::UsToTicks(2000);
    ticks[1] = RcPacking::UsToTicks(1505);
    ticks[2] = RcPacking::UsToTicks(1500);
    ticks[3] = RcPacking::UsToTicks(1000);
    ticks[4] = RcPacking::UsToTicks(1900);

    std::vector<std::uint8_t> frame(25, 0);
    frame[0] = 0x0F;
    RcPacking::Pack11x16(ticks, &frame[1]);
    src.Push(frame);
    rc.Update(100);

    RcCommand cmd{};
    CHECK(rc.GetCommand(cmd));
    CHECK(cmd.valid);
    CHECK_NEAR(cmd.roll, 1.0f, 0.01f);
    CHECK_NEAR(cmd.pitch, 0.0f, 1e-6f);
    CHECK_NEAR(cmd.throttle, 0.5f, 0.01f);
    CHECK_NEAR(cmd.yaw, -1.0f, 0.01f);
    CHECK(cmd.arm_switch);

    // Failsafe zeroes all axes and clears valid & arm_switch
    frame[23] = 0x08;
    src.Push(frame);
    rc.Update(110);
    CHECK(!rc.GetCommand(cmd));
    CHECK(!cmd.valid);
    CHECK(!cmd.arm_switch);
    CHECK_NEAR(cmd.throttle, 0.0f, 1e-6f);
    CHECK_NEAR(cmd.roll, 0.0f, 1e-6f);
}
