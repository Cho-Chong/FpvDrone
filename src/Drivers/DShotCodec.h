#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace Drone::DShotCodec
{

// Standard DShot special command values (0 = disarmed, 1..47 = commands, 48..2047 = throttle)
enum class Command : std::uint16_t
{
    MotorStop              = 0U,
    Beep1                  = 1U,
    Beep2                  = 2U,
    Beep3                  = 3U,
    Beep4                  = 4U,
    Beep5                  = 5U,
    EscInfo                = 6U,
    SpinDirection1         = 7U,
    SpinDirection2         = 8U,
    ThreeDModeOff          = 9U,
    ThreeDModeOn           = 10U,
    SaveSettings           = 12U,
    SpinDirectionNormal    = 20U, // Normal spin (exit Turtle mode)
    SpinDirectionReversed  = 21U, // Reversed spin (Turtle mode)
};

constexpr std::uint16_t kMinThrottleValue = 48U;
constexpr std::uint16_t kMaxThrottleValue = 2047U;
constexpr std::uint16_t kThrottleSpan     = kMaxThrottleValue - kMinThrottleValue; // 1999

// Packs an 11-bit DShot value (0..2047) + telemetry bit + 4-bit CRC (inverted CRC for Bidirectional DShot)
constexpr std::uint16_t PackFrame(
    std::uint16_t value_11bit,
    bool request_telemetry,
    bool bidirectional) noexcept
{
    const std::uint16_t v11   = static_cast<std::uint16_t>(value_11bit & 0x07FFU);
    const std::uint16_t val12 = static_cast<std::uint16_t>((v11 << 1U) | (request_telemetry ? 1U : 0U));

    std::uint16_t crc = (val12 ^ (val12 >> 4U) ^ (val12 >> 8U)) & 0x000FU;
    if (bidirectional)
    {
        crc = (~crc) & 0x000FU;
    }
    return static_cast<std::uint16_t>((val12 << 4U) | crc);
}

// Converts normalized throttle [0.0f, 1.0f] into a 16-bit DShot frame (0 when !armed)
constexpr std::uint16_t EncodeThrottle(
    float normalized_throttle,
    bool armed,
    bool bidirectional,
    bool request_telemetry = false) noexcept
{
    if (!armed || normalized_throttle <= 0.0f)
    {
        return PackFrame(0U, false, bidirectional);
    }

    const float clamped = std::clamp(normalized_throttle, 0.0f, 1.0f);
    const auto scaled   = static_cast<std::uint16_t>(clamped * static_cast<float>(kThrottleSpan) + 0.5f);
    const std::uint16_t val11 = static_cast<std::uint16_t>(
        std::min<std::uint32_t>(kMaxThrottleValue, static_cast<std::uint32_t>(kMinThrottleValue) + scaled));

    return PackFrame(val11, request_telemetry, bidirectional);
}

// --- Bidirectional DShot GCR 21-bit -> eRPM / Mechanical RPM Decoder ---

// Inverse 5b/4b GCR lookup table (0xFF = invalid 5-bit GCR symbol)
inline constexpr std::array<std::uint8_t, 32> kGcr5bTo4b = {
    0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU,
    0xFFU, 0x09U, 0x0AU, 0x0BU, 0xFFU, 0x0DU, 0x0EU, 0x0FU,
    0xFFU, 0xFFU, 0x02U, 0x03U, 0xFFU, 0x05U, 0x06U, 0x07U,
    0xFFU, 0x00U, 0x08U, 0x01U, 0xFFU, 0x04U, 0x0CU, 0xFFU,
};

// Decodes a 21-bit NRZI wire word (MSB = first bit after falling start edge = 0) into mechanical RPM.
// Returns true if GCR symbols and 4-bit inverted CRC are valid (rpm_out = 0 when motor is stopped).
constexpr bool DecodeRaw21ToRpm(
    std::uint32_t raw21,
    std::uint8_t motor_poles,
    std::uint32_t& rpm_out) noexcept
{
    // Undo NRZI transition encoding -> 20-bit GCR word
    const std::uint32_t gcr20 = (raw21 ^ (raw21 >> 1U)) & 0xFFFFFU;

    const std::uint8_t n3 = kGcr5bTo4b[(gcr20 >> 15U) & 0x1FU];
    const std::uint8_t n2 = kGcr5bTo4b[(gcr20 >> 10U) & 0x1FU];
    const std::uint8_t n1 = kGcr5bTo4b[(gcr20 >> 5U)  & 0x1FU];
    const std::uint8_t n0 = kGcr5bTo4b[gcr20 & 0x1FU];

    if ((n3 | n2 | n1 | n0) & 0xF0U)
    {
        return false; // Invalid 5b/4b symbol
    }

    const std::uint16_t pkt16 = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(n3) << 12U)
        | (static_cast<std::uint16_t>(n2) << 8U)
        | (static_cast<std::uint16_t>(n1) << 4U)
        | static_cast<std::uint16_t>(n0));

    // Verify 4-bit inverted CRC: XOR of all four nibbles must equal 0x0F
    if (((pkt16 ^ (pkt16 >> 4U) ^ (pkt16 >> 8U) ^ (pkt16 >> 12U)) & 0x0FU) != 0x0FU)
    {
        return false;
    }

    const std::uint16_t raw12 = static_cast<std::uint16_t>(pkt16 >> 4U);
    if (raw12 == 0x0FFFU || raw12 == 0U)
    {
        rpm_out = 0U;
        return true;
    }

    const std::uint32_t shift     = (raw12 >> 9U) & 0x07U;
    const std::uint32_t mantissa  = raw12 & 0x01FFU;
    const std::uint32_t period_us = mantissa << shift;
    if (period_us == 0U)
    {
        rpm_out = 0U;
        return true;
    }

    const std::uint32_t pole_pairs = std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(motor_poles) / 2U);
    const std::uint32_t erpm       = (60000000U + (period_us / 2U)) / period_us;
    rpm_out                        = (erpm + (pole_pairs / 2U)) / pole_pairs;
    return true;
}

/**
 * Extracts a 21-bit NRZI word for one GPIO pin mask from an oversampled GPIOx->IDR buffer
 * using edge-resynced run-length quantization (default 4x oversampling @ 3.0 MHz for 750 kbps GCR).
 */
inline bool DecodeOversampledIdrToRpm(
    const std::uint16_t* idr_samples,
    std::size_t sample_count,
    std::uint16_t pin_mask,
    std::uint8_t samples_per_bit,
    std::uint8_t motor_poles,
    std::uint32_t& rpm_out) noexcept
{
    if (idr_samples == nullptr || sample_count < 24U || samples_per_bit == 0U)
    {
        return false;
    }

    // 1. Locate leading falling edge (idle HIGH -> start bit LOW)
    std::size_t idx = 0U;
    while (idx < sample_count && (idr_samples[idx] & pin_mask) != 0U)
    {
        ++idx;
    }
    if (idx >= sample_count)
    {
        return false; // No reply frame observed on wire
    }

    // 2. Accumulate 21 wire bits via edge-resynced run lengths
    std::uint32_t raw21    = 0U;
    std::uint32_t bits_got = 0U;
    const std::uint32_t half_bit = static_cast<std::uint32_t>(samples_per_bit) / 2U;

    while (idx < sample_count && bits_got < 21U)
    {
        const std::uint32_t level = ((idr_samples[idx] & pin_mask) != 0U) ? 1U : 0U;
        std::uint32_t run_len = 0U;
        while (idx < sample_count && (((idr_samples[idx] & pin_mask) != 0U ? 1U : 0U) == level))
        {
            ++run_len;
            ++idx;
        }

        // If the final HIGH bit merges into the idle-HIGH tail, pad remaining bits with 1
        std::uint32_t nbits = (run_len + half_bit) / samples_per_bit;
        if (nbits == 0U)
        {
            nbits = 1U;
        }
        if (idx >= sample_count && level == 1U && (bits_got + nbits) < 21U)
        {
            nbits = 21U - bits_got;
        }
        if ((bits_got + nbits) > 21U)
        {
            nbits = 21U - bits_got;
        }

        for (std::uint32_t b = 0U; b < nbits; ++b)
        {
            raw21 = (raw21 << 1U) | level;
        }
        bits_got += nbits;
    }

    while (bits_got < 21U)
    {
        raw21 = (raw21 << 1U) | 1U;
        ++bits_got;
    }

    return DecodeRaw21ToRpm(raw21, motor_poles, rpm_out);
}

} // namespace Drone::DShotCodec
