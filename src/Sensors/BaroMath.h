#pragma once

#include <cmath>

// International Standard Atmosphere (ISA) hypsometric constants for the troposphere (< 11 km):
//   h = (T0 / L) * (1 - (P / P0)^(R * L / (g * M)))
//   T0 / L           = 288.15 K / 0.0065 K/m          ~= 44330.0 m
//   R * L / (g * M)  = 8.31432 * 0.0065 / (9.80665 * 0.0289644) ~= 0.190263..0.190295
#define BARO_ISA_SCALE_HEIGHT_M   44330.0f
#define BARO_ISA_PRESSURE_EXP     0.190295f

namespace Drone::BaroMath
{

// International barometric formula: height (m) of pressure p relative to reference pressure p0
inline float PressureToAltitudeM(float p_pa, float p0_pa) noexcept
{
    if (p_pa <= 0.0f || p0_pa <= 0.0f)
    {
        return 0.0f;
    }
    return BARO_ISA_SCALE_HEIGHT_M * (1.0f - std::pow(p_pa / p0_pa, BARO_ISA_PRESSURE_EXP));
}

} // namespace Drone::BaroMath
