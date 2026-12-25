#include <cmath>

#include "Drivers/Bmp280.h"
#include "Sensors/BaroManager.h"
#include "Sensors/BaroMath.h"
#include "TestFramework.h"
#include "fakes/FakeDevices.h"
#include "fakes/FakeI2cBus.h"
#include "fakes/TestLog.h"

using namespace Drone;

// ---------------- Bmp280 driver over a fake I2C bus ----------------

TEST(Bmp280, InitConfiguresAndLogsReady)
{
    TestLog::Enable();
    TestLog::Clear();
    Fakes::FakeBmp280Bus bus;
    bus.LoadDatasheetCalibration();
    Bmp280 baro(bus);
    CHECK(baro.Init());
    CHECK(baro.IsHealthy());
    CHECK_EQ(bus.soft_resets, 1);
    CHECK_EQ(bus.regs[0xF4], 0x33); // T x1, P x8, normal mode
    CHECK_EQ(bus.regs[0xF5], 0x08); // IIR 4
    CHECK(TestLog::Contains(TestLog::Drain(), "bmp280: ready"));
}

TEST(Bmp280, NoAckFailsCleanly)
{
    TestLog::Enable();
    TestLog::Clear();
    Fakes::FakeBmp280Bus bus;
    bus.nack = true;
    Bmp280 baro(bus);
    CHECK(!baro.Init());
    CHECK(!baro.IsHealthy());
    CHECK(TestLog::Contains(TestLog::Drain(), "E:bmp280: no ACK"));
}

TEST(Bmp280, WrongChipIdRejected)
{
    TestLog::Enable();
    TestLog::Clear();
    Fakes::FakeBmp280Bus bus;
    bus.regs[0xD0] = 0x42;
    Bmp280 baro(bus);
    CHECK(!baro.Init());
    CHECK(TestLog::Contains(TestLog::Drain(), "unexpected chip id"));
}

TEST(Bmp280, AllZeroCalibrationRejected)
{
    TestLog::Enable();
    TestLog::Clear();
    Fakes::FakeBmp280Bus bus; // trim registers left at 0 (e.g. NVM not loaded)
    Bmp280 baro(bus);
    CHECK(!baro.Init());
    CHECK(TestLog::Contains(TestLog::Drain(), "calibration data invalid"));
}

TEST(Bmp280, ReadMatchesDatasheetExample)
{
    TestLog::Enable();
    Fakes::FakeBmp280Bus bus;
    bus.LoadDatasheetCalibration();
    Bmp280 baro(bus);
    CHECK(baro.Init());
    bus.SetRawAdc(415148, 519888); // Bosch worked example
    BaroRaw r;
    CHECK(baro.Read(r));
    CHECK_NEAR(r.temp_c, 25.08, 0.01);
    CHECK_NEAR(r.pressure_pa, 100653.27, 0.1);
}

TEST(Bmp280, SkippedConversionIsNotABusFailure)
{
    TestLog::Enable();
    Fakes::FakeBmp280Bus bus;
    bus.LoadDatasheetCalibration();
    Bmp280 baro(bus);
    CHECK(baro.Init());
    bus.SetRawAdc(0x80000, 0x80000);
    BaroRaw r;
    CHECK(!baro.Read(r));
    CHECK(baro.IsHealthy());
}

TEST(Bmp280, ImplausiblePressureMarksUnhealthy)
{
    TestLog::Enable();
    Fakes::FakeBmp280Bus bus;
    bus.LoadDatasheetCalibration();
    Bmp280 baro(bus);
    CHECK(baro.Init());
    bus.SetRawAdc(1000, 519888); // decodes far outside 30..110 kPa
    BaroRaw r;
    CHECK(!baro.Read(r));
    CHECK(!baro.IsHealthy());
}

TEST(Bmp280, BusErrorDuringReadMarksUnhealthy)
{
    TestLog::Enable();
    Fakes::FakeBmp280Bus bus;
    bus.LoadDatasheetCalibration();
    Bmp280 baro(bus);
    CHECK(baro.Init());
    bus.nack = true;
    BaroRaw r;
    CHECK(!baro.Read(r));
    CHECK(!baro.IsHealthy());
}

// ---------------- Altitude math ----------------

TEST(BaroMath, StandardAtmosphereHeights)
{
    CHECK_NEAR(BaroMath::PressureToAltitudeM(101325.0f, 101325.0f), 0.0, 1e-3);
    CHECK_NEAR(BaroMath::PressureToAltitudeM(89874.6f, 101325.0f), 1000.0, 5.0);  // ISA: 1000 m = 89.875 kPa
    CHECK_NEAR(BaroMath::PressureToAltitudeM(101313.0f, 101325.0f), 1.0, 0.1);   // ~12 Pa per metre
    CHECK(BaroMath::PressureToAltitudeM(101400.0f, 101325.0f) < 0.0f);           // higher pressure = below ref
    CHECK_EQ(BaroMath::PressureToAltitudeM(0.0f, 101325.0f), 0.0f);
}

// ---------------- BaroManager ----------------

namespace
{
struct BaroRig
{
    Fakes::FakeBarometer fake;
    BaroManager mgr;
    std::uint32_t t = 0;
    BaroRig() { (void)mgr.Register(&fake); }
    void Tick(float pressure)
    {
        fake.next.pressure_pa = pressure;
        t += 20;
        mgr.Update(t);
    }
};
} // namespace

TEST(BaroManager, NothingPublishedUntilGroundReferenceIsBuilt)
{
    BaroRig r;
    CHECK(r.mgr.Init());
    BaroSample s;
    for (std::uint32_t i = 0; i < BaroManager::kGroundRefSamples; ++i)
    {
        CHECK(!r.mgr.GetLatest(s));
        r.Tick(101325.0f);
    }
    r.Tick(101325.0f);
    CHECK(r.mgr.GetLatest(s));
    CHECK(s.valid);
    CHECK_NEAR(s.altitude_m, 0.0, 0.05);
}

TEST(BaroManager, TracksAltitudeAndClimbRate)
{
    BaroRig r;
    CHECK(r.mgr.Init());
    for (int i = 0; i < 40; ++i) { r.Tick(101325.0f); }

    // Climb at ~2 m/s for 2 seconds (50 Hz): pressure falls ~12 Pa per metre
    BaroSample s;
    float alt_true = 0.0f;
    for (int i = 0; i < 100; ++i)
    {
        alt_true += 2.0f * 0.02f;
        r.Tick(101325.0f - 12.0f * alt_true);
    }
    CHECK(r.mgr.GetLatest(s));
    CHECK_NEAR(s.climb_rate_mps, 2.0, 0.4);
    CHECK_NEAR(s.altitude_m, alt_true, 0.6);

    for (int i = 0; i < 150; ++i) { r.Tick(101325.0f - 12.0f * alt_true); } // hover
    CHECK(r.mgr.GetLatest(s));
    CHECK_NEAR(s.climb_rate_mps, 0.0, 0.1);
    CHECK_NEAR(s.altitude_m, alt_true, 0.15);
}

TEST(BaroManager, ReadFailuresInvalidateAfterThreshold)
{
    BaroRig r;
    CHECK(r.mgr.Init());
    for (int i = 0; i < 40; ++i) { r.Tick(101325.0f); }
    BaroSample s;
    CHECK(r.mgr.GetLatest(s));
    CHECK(s.valid);

    r.fake.fail_reads = 100;
    for (std::uint32_t i = 0; i < BaroManager::kInvalidAfterFailures - 1; ++i) { r.Tick(101325.0f); }
    CHECK(r.mgr.GetLatest(s));
    CHECK(s.valid); // still within tolerance
    r.Tick(101325.0f);
    CHECK(r.mgr.GetLatest(s));
    CHECK(!s.valid);
}

TEST(BaroManager, AbsentSensorIsInert)
{
    BaroRig r;
    r.fake.init_ok = false;
    CHECK(!r.mgr.Init());
    CHECK(!r.mgr.IsPresent());
    r.Tick(101325.0f);
    BaroSample s;
    CHECK(!r.mgr.GetLatest(s));

    BaroManager none;
    CHECK(!none.Init());
}
