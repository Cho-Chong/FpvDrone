#include <array>
#include <cstdint>
#include <vector>

#include "Drivers/DShotCodec.h"
#include "TestFramework.h"

using namespace Drone::DShotCodec;

namespace
{
// ---- Test-side BDShot ESC model: RPM -> GCR 21-bit NRZI word -> oversampled GPIO waveform ----
constexpr std::uint8_t kGcr4To5[16] = {0x19, 0x1B, 0x12, 0x13, 0x1D, 0x15, 0x16, 0x17,
                                       0x1A, 0x09, 0x0A, 0x0B, 0x1E, 0x0D, 0x0E, 0x0F};

std::uint32_t EncodeRpmToRaw21(std::uint32_t rpm, std::uint8_t poles)
{
    std::uint16_t raw12 = 0x0FFF; // stopped
    if (rpm > 0)
    {
        const std::uint32_t erpm = rpm * (poles / 2U);
        std::uint32_t period_us = 60000000U / erpm;
        std::uint32_t shift = 0;
        while ((period_us >> shift) > 511U && shift < 7U) { ++shift; }
        raw12 = static_cast<std::uint16_t>((shift << 9U) | ((period_us >> shift) & 0x1FFU));
    }
    const std::uint16_t crc = (~(raw12 ^ (raw12 >> 4) ^ (raw12 >> 8))) & 0xF;
    const std::uint16_t pkt = static_cast<std::uint16_t>((raw12 << 4) | crc);

    std::uint32_t gcr20 = 0;
    for (int n = 3; n >= 0; --n) { gcr20 = (gcr20 << 5) | kGcr4To5[(pkt >> (4 * n)) & 0xF]; }

    std::uint32_t raw21 = 0, prev = 0; // bit 20 = start bit (low)
    for (int i = 19; i >= 0; --i)
    {
        prev ^= (gcr20 >> i) & 1U;
        raw21 = (raw21 << 1U) | prev;
    }
    return raw21;
}

// Oversampled IDR capture: idle high, 21 wire bits (stretch = clock skew), idle high tail
std::vector<std::uint16_t> Waveform(std::uint32_t raw21, double samples_per_bit, std::size_t lead, std::size_t total,
                                    std::uint16_t pin_mask, std::uint16_t other_bits = 0)
{
    std::vector<std::uint16_t> s(total, static_cast<std::uint16_t>(pin_mask | other_bits));
    for (std::size_t i = 0; i < total; ++i)
    {
        if (i < lead) { continue; }
        const double bit_f = static_cast<double>(i - lead) / samples_per_bit;
        const int bit = static_cast<int>(bit_f);
        if (bit < 21)
        {
            const bool level = ((raw21 >> (20 - bit)) & 1U) != 0;
            s[i] = static_cast<std::uint16_t>((level ? pin_mask : 0) | other_bits);
        }
    }
    return s;
}
} // namespace

TEST(DShot, PackFrameKnownVectors)
{
    CHECK_EQ(PackFrame(1046, false, false), 0x82C6);
    CHECK_EQ(PackFrame(1046, false, true), 0x82C9); // inverted CRC for bidirectional
    CHECK_EQ(PackFrame(0, false, false), 0x0000);
    CHECK_EQ(PackFrame(0, false, true), 0x000F);
}

TEST(DShot, TelemetryBitIsBit4)
{
    const std::uint16_t f = PackFrame(100, true, false);
    CHECK_EQ((f >> 4) & 1U, 1U);
    CHECK_EQ((f >> 5) & 0x7FFU, 100U);
}

TEST(DShot, DisarmedIsAlwaysZero)
{
    CHECK_EQ(EncodeThrottle(1.0f, false, false), 0x0000);
    CHECK_EQ(EncodeThrottle(1.0f, false, true), 0x000F);
}

TEST(DShot, ThrottleRangeAndClamp)
{
    auto val = [](float t) { return (EncodeThrottle(t, true, false) >> 5) & 0x7FF; };
    CHECK_EQ(val(1e-9f), 48U);   // lowest armed value is 48 (0..47 are reserved for commands)
    CHECK_EQ(val(1.0f), 2047U);
    CHECK_EQ(val(5.0f), 2047U);  // clamp high
    CHECK_EQ(val(-1.0f), 0U);    // negative => stop
    CHECK_NEAR(val(0.5f), 1047, 2);
}

TEST(DShot, ThrottleIsMonotonic)
{
    std::uint32_t prev = 0;
    for (int i = 0; i <= 1000; ++i)
    {
        const std::uint32_t v = (EncodeThrottle(i / 1000.0f, true, false) >> 5) & 0x7FF;
        CHECK(v >= prev);
        prev = v;
    }
}

TEST(DShot, FrameCrcAlwaysValid)
{
    for (std::uint16_t v = 0; v < 2048; ++v)
    {
        for (int bidir = 0; bidir < 2; ++bidir)
        {
            const std::uint16_t f = PackFrame(v, false, bidir != 0);
            const std::uint16_t val12 = f >> 4;
            std::uint16_t crc = (val12 ^ (val12 >> 4) ^ (val12 >> 8)) & 0xF;
            if (bidir) { crc = (~crc) & 0xF; }
            CHECK_EQ(crc, static_cast<std::uint16_t>(f & 0xF));
        }
    }
}

TEST(DShot, GcrTableMatchesEncoder)
{
    for (std::uint8_t n = 0; n < 16; ++n) { CHECK_EQ(kGcr5bTo4b[kGcr4To5[n]], n); }
}

TEST(DShot, DecodeRaw21RoundTripsRpm)
{
    for (std::uint32_t rpm : {500U, 1000U, 5000U, 8571U, 15000U, 22000U, 30000U, 40000U})
    {
        std::uint32_t got = 12345;
        const bool ok = DecodeRaw21ToRpm(EncodeRpmToRaw21(rpm, 14), 14, got);
        CHECK(ok);
        CHECK_NEAR(got, rpm, rpm * 0.02 + 5); // 9-bit mantissa quantization
    }
}

TEST(DShot, DecodeStoppedMotorIsZero)
{
    std::uint32_t rpm = 99;
    CHECK(DecodeRaw21ToRpm(EncodeRpmToRaw21(0, 14), 14, rpm));
    CHECK_EQ(rpm, 0U);
}

TEST(DShot, DecodeRejectsAnySingleBitFlip)
{
    const std::uint32_t good = EncodeRpmToRaw21(12000, 14);
    int accepted = 0;
    for (int b = 0; b < 20; ++b) // bit 20 is the start bit (not data)
    {
        std::uint32_t rpm = 0;
        if (DecodeRaw21ToRpm(good ^ (1U << b), 14, rpm)) { ++accepted; }
    }
    CHECK_EQ(accepted, 0); // GCR symbol validity + 4-bit CRC must catch every single-bit error
}

TEST(DShot, OversampledWaveformDecodesAllFourPins)
{
    // Four motors on PC6..PC9 with different RPM; other pins carry unrelated activity
    const std::uint32_t rpms[4] = {3000, 9000, 18000, 26000};
    for (int pin = 0; pin < 4; ++pin)
    {
        const std::uint16_t mask = static_cast<std::uint16_t>(1U << (6 + pin));
        const std::uint16_t others = static_cast<std::uint16_t>(0x0003 | (pin == 1 ? 0x0200 : 0)); // PC0/1 + a neighbour high
        const auto wave = Waveform(EncodeRpmToRaw21(rpms[pin], 14), 8.0, 24, 408, mask, others);
        std::uint32_t got = 0;
        const bool ok = DecodeOversampledIdrToRpm(wave.data(), wave.size(), mask, 8, 14, got);
        CHECK(ok);
        CHECK_NEAR(got, rpms[pin], rpms[pin] * 0.02 + 5);
    }
}

TEST(DShot, OversampledDecodeToleratesClockSkew)
{
    // ESC bit clock +/- 3% vs. our 8x sampling (BLHeli_32 internal oscillators drift)
    for (double skew : {0.97, 0.985, 1.0, 1.015, 1.03})
    {
        const std::uint16_t mask = 1U << 7;
        const auto wave = Waveform(EncodeRpmToRaw21(14000, 14), 8.0 * skew, 20, 408, mask);
        std::uint32_t got = 0;
        CHECK(DecodeOversampledIdrToRpm(wave.data(), wave.size(), mask, 8, 14, got));
        CHECK_NEAR(got, 14000, 14000 * 0.02);
    }
}

TEST(DShot, NoReplyOnWireIsRejected)
{
    std::vector<std::uint16_t> idle(408, 0x03C0); // all lines stay high
    std::uint32_t rpm = 0;
    CHECK(!DecodeOversampledIdrToRpm(idle.data(), idle.size(), 1U << 6, 8, 14, rpm));
    CHECK(!DecodeOversampledIdrToRpm(nullptr, 0, 1U << 6, 8, 14, rpm));
}
