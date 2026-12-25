#pragma once

#include <cstdint>

/**
 * Bosch BMP280 fixed-point temperature & pressure compensation formulas.
 *
 * Source: Bosch Sensortec BMP280 Datasheet (BST-BMP280-DS001),
 *   - Section 4.2.2, Table 17: Trimming parameter NVM register layout (0x88..0x9F, 24 bytes)
 *   - Section 4.2.3:           32-bit temperature & 64-bit pressure compensation algorithms
 *
 * Why all the bit-shifts exist:
 *   The BMP280 outputs 20-bit raw ADC counts (adc_t, adc_p) and stores 12 factory-calibrated
 *   polynomial coefficients (dig_T1..T3, dig_P1..P9) in on-chip NVM. To avoid floating-point
 *   math on MCUs without an FPU, Bosch expresses the 2nd-order temperature polynomial and the
 *   3rd-order temperature-compensated pressure polynomial in binary fixed-point (Q-format)
 *   arithmetic. Each shift aligns decimal/binary points between terms so intermediate products
 *   stay inside int32 / int64 without overflowing.
 */

// --- NVM Calibration Block Layout (24 bytes starting at register 0x88, little-endian) ---
#define BMP280_CALIB_BLOCK_BYTES   24
#define BMP280_CALIB_OFF_T1        0   // uint16 dig_T1 (0x88..0x89): temp offset base
#define BMP280_CALIB_OFF_T2        2   // int16  dig_T2 (0x8A..0x8B): linear temp gain
#define BMP280_CALIB_OFF_T3        4   // int16  dig_T3 (0x8C..0x8D): quadratic temp term
#define BMP280_CALIB_OFF_P1        6   // uint16 dig_P1 (0x8E..0x8F): pressure sensitivity scale
#define BMP280_CALIB_OFF_P2        8   // int16  dig_P2 (0x90..0x91): linear temp-to-sensitivity
#define BMP280_CALIB_OFF_P3        10  // int16  dig_P3 (0x92..0x93): quadratic temp-to-sensitivity
#define BMP280_CALIB_OFF_P4        12  // int16  dig_P4 (0x94..0x95): pressure offset base
#define BMP280_CALIB_OFF_P5        14  // int16  dig_P5 (0x96..0x97): linear temp-to-offset
#define BMP280_CALIB_OFF_P6        16  // int16  dig_P6 (0x98..0x99): quadratic temp-to-offset
#define BMP280_CALIB_OFF_P7        18  // int16  dig_P7 (0x9A..0x9B): final pressure offset
#define BMP280_CALIB_OFF_P8        20  // int16  dig_P8 (0x9C..0x9D): linear pressure nonlinearity
#define BMP280_CALIB_OFF_P9        22  // int16  dig_P9 (0x9E..0x9F): quadratic pressure nonlinearity

// --- Temperature Compensation Fixed-Point Constants (Datasheet Sec. 4.2.3, int32) ---
// adc_t is a 20-bit raw reading; dig_T1 is scaled to match (adc_t / 16).
#define BMP280_T_VAR1_ADC_SHIFT    3   // adc_t / 2^3  (leaves 1 extra fractional bit vs. dig_T1)
#define BMP280_T_VAR1_T1_SHIFT     1   // dig_T1 * 2^1 (aligns dig_T1 to adc_t >> 3)
#define BMP280_T_VAR1_OUT_SHIFT    11  // Scales linear term (var1) into t_fine units (1/5120 degC)

#define BMP280_T_VAR2_ADC_SHIFT    4   // adc_t / 2^4  (aligns adc_t directly to dig_T1)
#define BMP280_T_VAR2_SQ_SHIFT     12  // Prevents (d * d) * dig_T3 from overflowing int32
#define BMP280_T_VAR2_OUT_SHIFT    14  // Scales quadratic term (var2) into t_fine units (1/5120 degC)

// Converts t_fine (1/5120 degC resolution) -> centi-degrees C (0.01 degC):
//   T_centi = t_fine * (100 / 5120) = t_fine * (5 / 256) = (t_fine * 5 + 128) >> 8
#define BMP280_T_FINE_SCALE_NUM    5
#define BMP280_T_FINE_ROUND_BIAS   128 // +0.5 LSB rounding before >> 8
#define BMP280_T_FINE_OUT_SHIFT    8   // Divide by 256

// --- Pressure Compensation Fixed-Point Constants (Datasheet Sec. 4.2.3, int64 -> Q24.8 Pa) ---
// Step 1: Center t_fine around 25.0 degC (25.0 * 5120 = 128000) to keep polynomial terms small.
#define BMP280_P_TFINE_25C_OFFSET  128000

// Step 2: Temperature-dependent pressure OFFSET (var2) = P6*dT^2 + P5*dT*2^17 + P4*2^35
#define BMP280_P_P5_SHIFT          17  // Aligns (dT * dig_P5) to (dT^2 * dig_P6) binary point
#define BMP280_P_P4_SHIFT          35  // Aligns constant dig_P4 to the same Q-format as var2

// Step 3: Temperature-dependent pressure SENSITIVITY (var1):
//   var1 = (1 + P3*dT^2/2^55 + P2*dT/2^35) * P1 * 2^14
#define BMP280_P_P3_SHIFT          8   // Scales (dT^2 * dig_P3) before adding to P2 term
#define BMP280_P_P2_SHIFT          12  // Aligns (dT * dig_P2) to the scaled P3 term
#define BMP280_P_SENS_UNITY_SHIFT  47  // Fixed-point "1.0" unity term (2^47) added before * dig_P1
#define BMP280_P_SENS_OUT_SHIFT    33  // Scales sensitivity denominator into range for division

// Step 4: Invert raw 20-bit pressure ADC count and divide by sensitivity:
//   2^20 = 1,048,576 (full-scale 20-bit ADC; BMP280 ADC decreases as pressure increases).
#define BMP280_P_ADC_FULL_SCALE    1048576
#define BMP280_P_ADC_ALIGN_SHIFT   31  // Aligns (2^20 - adc_p) to var2 before subtraction
#define BMP280_P_PA_NUMERATOR      3125 // Exact factor (100000 / 32) converting counts -> Pa*256*256

// Step 5: 2nd-order pressure nonlinearity correction (P8, P9) and final offset (P7):
//   Result is Q24.8 unsigned fixed-point Pascals (divide by 256.0f for Pascals).
#define BMP280_P_P9_PRE_SHIFT      13  // Right-shifts p before squaring so p9 * p^2 fits int64
#define BMP280_P_P9_OUT_SHIFT      25  // Scales quadratic pressure term back into p units
#define BMP280_P_P8_OUT_SHIFT      19  // Scales linear pressure term back into p units
#define BMP280_P_FINAL_SHIFT       8   // Converts intermediate p into Q24.8 Pa (Pa * 256)
#define BMP280_P_P7_SHIFT          4   // Aligns dig_P7 (1/16 Pa units) to Q24.8 (1/256 Pa: 256/16 = 2^4)

namespace Drone::Bmp280Math
{

struct Calib
{
    std::uint16_t t1 = 0U;
    std::int16_t  t2 = 0, t3 = 0;
    std::uint16_t p1 = 0U;
    std::int16_t  p2 = 0, p3 = 0, p4 = 0, p5 = 0, p6 = 0, p7 = 0, p8 = 0, p9 = 0;
};

// Parses the 24-byte little-endian calibration block read from NVM registers 0x88..0x9F
constexpr Calib ParseCalib(const std::uint8_t (&b)[BMP280_CALIB_BLOCK_BYTES]) noexcept
{
    auto u16 = [&](int off) { return static_cast<std::uint16_t>(b[off] | (b[off + 1] << 8)); };
    auto s16 = [&](int off) { return static_cast<std::int16_t>(u16(off)); };

    Calib c;
    c.t1 = u16(BMP280_CALIB_OFF_T1);
    c.t2 = s16(BMP280_CALIB_OFF_T2);
    c.t3 = s16(BMP280_CALIB_OFF_T3);
    c.p1 = u16(BMP280_CALIB_OFF_P1);
    c.p2 = s16(BMP280_CALIB_OFF_P2);
    c.p3 = s16(BMP280_CALIB_OFF_P3);
    c.p4 = s16(BMP280_CALIB_OFF_P4);
    c.p5 = s16(BMP280_CALIB_OFF_P5);
    c.p6 = s16(BMP280_CALIB_OFF_P6);
    c.p7 = s16(BMP280_CALIB_OFF_P7);
    c.p8 = s16(BMP280_CALIB_OFF_P8);
    c.p9 = s16(BMP280_CALIB_OFF_P9);
    return c;
}

// Bosch BMP280_compensate_T_int32: returns temperature in 0.01 degC (e.g. 2508 = 25.08 degC)
// and outputs high-resolution t_fine (1/5120 degC) required by CompensatePressure().
constexpr std::int32_t CompensateTemp(const Calib& c, std::int32_t adc_t, std::int32_t& t_fine) noexcept
{
    const std::int32_t var1 =
        (((adc_t >> BMP280_T_VAR1_ADC_SHIFT)
          - (static_cast<std::int32_t>(c.t1) << BMP280_T_VAR1_T1_SHIFT))
         * static_cast<std::int32_t>(c.t2))
        >> BMP280_T_VAR1_OUT_SHIFT;

    const std::int32_t d = (adc_t >> BMP280_T_VAR2_ADC_SHIFT) - static_cast<std::int32_t>(c.t1);
    const std::int32_t var2 =
        (((d * d) >> BMP280_T_VAR2_SQ_SHIFT) * static_cast<std::int32_t>(c.t3))
        >> BMP280_T_VAR2_OUT_SHIFT;

    t_fine = var1 + var2;
    return (t_fine * BMP280_T_FINE_SCALE_NUM + BMP280_T_FINE_ROUND_BIAS) >> BMP280_T_FINE_OUT_SHIFT;
}

// Bosch BMP280_compensate_P_int64: returns pressure in Q24.8 Pascals (Pa * 256), or 0 on div-by-zero
constexpr std::uint32_t CompensatePressure(const Calib& c, std::int32_t adc_p, std::int32_t t_fine) noexcept
{
    // 1. Temperature delta from 25.0 degC nominal calibration point
    std::int64_t var1 = static_cast<std::int64_t>(t_fine) - BMP280_P_TFINE_25C_OFFSET;

    // 2. Pressure bridge offset polynomial in dT (P4 + P5*dT + P6*dT^2)
    std::int64_t var2 = var1 * var1 * c.p6;
    var2 += (var1 * c.p5) << BMP280_P_P5_SHIFT;
    var2 += static_cast<std::int64_t>(c.p4) << BMP280_P_P4_SHIFT;

    // 3. Pressure bridge sensitivity polynomial in dT: P1 * (1 + P2*dT + P3*dT^2)
    var1 = ((var1 * var1 * c.p3) >> BMP280_P_P3_SHIFT) + ((var1 * c.p2) << BMP280_P_P2_SHIFT);
    var1 = (((static_cast<std::int64_t>(1) << BMP280_P_SENS_UNITY_SHIFT) + var1) * c.p1)
           >> BMP280_P_SENS_OUT_SHIFT;
    if (var1 == 0)
    {
        return 0U; // Guard against corrupted calibration / divide-by-zero
    }

    // 4. First-order compensated pressure from inverted 20-bit ADC count
    std::int64_t p = BMP280_P_ADC_FULL_SCALE - adc_p;
    p = (((p << BMP280_P_ADC_ALIGN_SHIFT) - var2) * BMP280_P_PA_NUMERATOR) / var1;

    // 5. Second-order pressure nonlinearity correction (P8*p + P9*p^2) + final offset (P7)
    var1 = (static_cast<std::int64_t>(c.p9) * (p >> BMP280_P_P9_PRE_SHIFT) * (p >> BMP280_P_P9_PRE_SHIFT))
           >> BMP280_P_P9_OUT_SHIFT;
    var2 = (static_cast<std::int64_t>(c.p8) * p) >> BMP280_P_P8_OUT_SHIFT;
    p = ((p + var1 + var2) >> BMP280_P_FINAL_SHIFT) + (static_cast<std::int64_t>(c.p7) << BMP280_P_P7_SHIFT);

    return static_cast<std::uint32_t>(p);
}

} // namespace Drone::Bmp280Math
