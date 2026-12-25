#pragma once

#include <cstdint>

#include "log.pb.h"

namespace Drone
{

/**
 * Normalized onboard power & analog RSSI telemetry reading.
 * Reuses the Nanopb-generated drone_PowerSample directly (logged without conversion).
 * Raw 12-bit ADC counts (0..4095) are included to simplify bench multimeter calibration.
 */
using PowerSample = drone_PowerSample;

/**
 * Board- and MCU-agnostic power sensing interface (VBAT, Current, Analog RSSI).
 */
class IPowerSense
{
public:
    virtual ~IPowerSense() = default;

    virtual bool Init() noexcept = 0;
    virtual bool ReadSample(PowerSample& out) noexcept = 0;
    virtual bool IsInitialized() const noexcept = 0;
};

} // namespace Drone
