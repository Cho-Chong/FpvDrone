#pragma once

#include <cstdint>

#include "log.pb.h"

namespace Drone
{

/**
 * Normalized barometer reading. Reuses the Nanopb-generated drone_BaroSample directly
 * (zero conversion when logged).
 */
using BaroSample = drone_BaroSample;

/**
 * Raw (driver-level) pressure + temperature. Altitude / climb-rate are derived by BaroManager
 * so every barometer backend (BMP280, DPS310, BMP388...) shares identical filtering.
 */
struct BaroRaw
{
    float pressure_pa = 0.0f;
    float temp_c      = 0.0f;
};

class IBarometer
{
public:
    virtual ~IBarometer() = default;

    virtual bool Init() noexcept = 0;

    // Blocking read of the latest completed conversion (task context)
    virtual bool Read(BaroRaw& out) noexcept = 0;

    virtual bool IsHealthy() const noexcept = 0;
};

} // namespace Drone
