#pragma once

#include <cstdint>

namespace Drone::Mpu6000Reg
{

// Verified against datasheets/sensors/MPU6000_RegisterMap_RM-MPU-6000A.pdf
// and datasheets/sensors/MPU6000_ProductSpec_PS-MPU-6000A.pdf

constexpr std::uint8_t kReadFlag = 0x80U; // Bit 7 = 1 for SPI Read, 0 for SPI Write

// Configuration & Interrupt Registers
constexpr std::uint8_t kSmplrtDiv       = 0x19U; // Sample Rate Divider
constexpr std::uint8_t kConfig          = 0x1AU; // DLPF Configuration
constexpr std::uint8_t kGyroConfig      = 0x1BU; // Gyroscope Full-Scale Range
constexpr std::uint8_t kAccelConfig     = 0x1CU; // Accelerometer Full-Scale Range
constexpr std::uint8_t kIntPinCfg       = 0x37U; // INT Pin / Bypass Enable Configuration
constexpr std::uint8_t kIntEnable       = 0x38U; // Interrupt Enable
constexpr std::uint8_t kIntStatus       = 0x3AU; // Interrupt Status

// 14-Byte Contiguous Sensor Burst Output (Big-Endian signed 16-bit)
constexpr std::uint8_t kAccelXoutH      = 0x3BU; // [0x3B..0x40] Accel X/Y/Z
constexpr std::uint8_t kTempOutH        = 0x41U; // [0x41..0x42] Die Temperature
constexpr std::uint8_t kGyroXoutH       = 0x43U; // [0x43..0x48] Gyro X/Y/Z

// Reset, Control, Power & ID Registers
constexpr std::uint8_t kSignalPathReset = 0x68U; // Analog/Digital Signal Path Reset
constexpr std::uint8_t kUserCtrl        = 0x6AU; // User Control (I2C_IF_DIS for SPI)
constexpr std::uint8_t kPwrMgmt1        = 0x6BU; // Power Management 1
constexpr std::uint8_t kPwrMgmt2        = 0x6CU; // Power Management 2
constexpr std::uint8_t kWhoAmI          = 0x75U; // Device ID (expected 0x68)

// Register Bit Masks / Values
constexpr std::uint8_t kWhoAmIExpected       = 0x68U;
constexpr std::uint8_t kPwrMgmt1DeviceReset  = 0x80U;
constexpr std::uint8_t kPwrMgmt1ClkPllZGyro  = 0x03U; // SLEEP=0, CLKSEL=3 (PLL with Z-gyro)
constexpr std::uint8_t kSignalPathResetAll   = 0x07U; // GYRO_RESET | ACCEL_RESET | TEMP_RESET
constexpr std::uint8_t kUserCtrlI2cIfDis     = 0x10U; // Disable primary I2C, enable SPI

constexpr std::uint8_t kConfigDlpf256Hz      = 0x00U; // 8 kHz gyro output rate (PS-MPU-6000A 6.6)
constexpr std::uint8_t kGyroConfigFs2000Dps  = 0x18U; // FS_SEL = 3 (+/-2000 deg/s, 16.4 LSB/dps)
constexpr std::uint8_t kAccelConfigFs16G     = 0x18U; // AFS_SEL = 3 (+/-16 g, 2048 LSB/g)
constexpr std::uint8_t kIntPinCfgClearAnyRd  = 0x10U; // INT_RD_CLEAR = 1 (clear INT on any read)
constexpr std::uint8_t kIntEnableDataRdy     = 0x01U; // DATA_RDY_EN = 1

// Physical Conversion Constants (RM-MPU-6000A 4.4, 4.5, 4.18)
constexpr float kGravityMps2       = 9.80665f;
constexpr float kDegToRad          = 0.017453292519943295f;
constexpr float kGyroLsbPerDps     = 16.4f;
constexpr float kAccelLsbPerG      = 2048.0f;
constexpr float kGyroScaleRadS     = kDegToRad / kGyroLsbPerDps;
constexpr float kAccelScaleMps2    = kGravityMps2 / kAccelLsbPerG;
constexpr float kTempLsbPerDegC    = 340.0f;
constexpr float kTempOffsetDegC    = 36.53f;

} // namespace Drone::Mpu6000Reg
