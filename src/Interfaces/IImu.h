#pragma once

#include <cstdint>

#include "log.pb.h"

namespace Drone
{

/**
 * Board-relative chip mounting orientation (matches Betaflight/ArduPilot conventions).
 * Matek F405-CTR mounts its MPU-6000 at Cw270.
 */
enum class ImuOrientation : std::uint8_t
{
    Cw0 = 0U,
    Cw90,
    Cw180,
    Cw270,
    Cw0Flip,
    Cw90Flip,
    Cw180Flip,
    Cw270Flip,
};

/**
 * Normalized IMU reading in FRD (Forward-Right-Down) body frame and SI units.
 * Reuses the Nanopb-generated drone_ImuSample directly (zero conversion/copy to log).
 */
using ImuSample = drone_ImuSample;

/**
 * Abstract IMU backend interface (implemented by Mpu6000, Icm42688p, Bmi270, etc.).
 * Supports both blocking initialization and async 8 kHz DMA burst reads.
 */
class IImu
{
public:
    virtual ~IImu() = default;

    // Blocking initialization at slow SPI clock (reset, WHO_AM_I check, sample rate, FSR, DLPF)
    virtual bool Init() noexcept = 0;

    // Non-blocking: kicks off an async SPI DMA burst read (e.g. 14 bytes on MPU-6000 / ICM-42688-P)
    virtual bool StartSampleDma() noexcept = 0;

    // Parses the latest sensor reading, applies LSB scaling + bias + orientation -> FRD body frame
    virtual bool ReadSample(ImuSample& out) noexcept = 0;

    // Health flag used by ImuManager for dual-IMU failover
    virtual bool IsHealthy() const noexcept = 0;
};

} // namespace Drone
