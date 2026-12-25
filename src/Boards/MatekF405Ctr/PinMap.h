#pragma once

#include <cstdint>

#include "stm32f4xx.h"

namespace Drone::Boards::MatekF405Ctr::Pins
{

// Verified against MATEKF405CTR/config.h (Betaflight) & MatekF405/hwdef.dat (ArduPilot)

// Status LED0 (Blue)
inline GPIO_TypeDef* const kBlueLedPort = GPIOB;
constexpr std::uint8_t     kBlueLedPin  = 9U;

// MicroSD Card (SPI3, AF6)
inline GPIO_TypeDef* const kSdSckPort   = GPIOB;
constexpr std::uint8_t     kSdSckPin    = 3U;
inline GPIO_TypeDef* const kSdMisoPort  = GPIOB;
constexpr std::uint8_t     kSdMisoPin   = 4U;
inline GPIO_TypeDef* const kSdMosiPort  = GPIOB;
constexpr std::uint8_t     kSdMosiPin   = 5U;
inline GPIO_TypeDef* const kSdCsPort    = GPIOC;
constexpr std::uint8_t     kSdCsPin     = 1U;

// MPU-6000 IMU (SPI1, AF5, CW270_DEG — ready for Phase 2)
inline GPIO_TypeDef* const kImuSckPort  = GPIOA;
constexpr std::uint8_t     kImuSckPin   = 5U;
inline GPIO_TypeDef* const kImuMisoPort = GPIOA;
constexpr std::uint8_t     kImuMisoPin  = 6U;
inline GPIO_TypeDef* const kImuMosiPort = GPIOA;
constexpr std::uint8_t     kImuMosiPin  = 7U;
inline GPIO_TypeDef* const kImuCsPort   = GPIOC;
constexpr std::uint8_t     kImuCsPin    = 2U;
inline GPIO_TypeDef* const kImuExtiPort = GPIOC;
constexpr std::uint8_t     kImuExtiPin  = 3U;

// Onboard Power & Analog RSSI Sensing (ADC1 + DMA2_Stream0 Ch 0)
inline GPIO_TypeDef* const kVbatPort    = GPIOC;
constexpr std::uint8_t     kVbatPin     = 5U;  // ADC1_IN15 (1K:10K divider)
constexpr std::uint8_t     kVbatAdcCh   = 15U;
inline GPIO_TypeDef* const kCurrPort    = GPIOC;
constexpr std::uint8_t     kCurrPin     = 4U;  // ADC1_IN14 (184 A sensor, ~17.9 mV/A)
constexpr std::uint8_t     kCurrAdcCh   = 14U;
inline GPIO_TypeDef* const kRssiPort    = GPIOB;
constexpr std::uint8_t     kRssiPin     = 1U;  // ADC1_IN9  (0..3.3 V analog RSSI pad)
constexpr std::uint8_t     kRssiAdcCh   = 9U;

// Barometer BMP280 (I2C1, AF4, address 0x76)
inline GPIO_TypeDef* const kBaroSclPort = GPIOB;
constexpr std::uint8_t     kBaroSclPin  = 6U;  // I2C1_SCL
inline GPIO_TypeDef* const kBaroSdaPort = GPIOB;
constexpr std::uint8_t     kBaroSdaPin  = 7U;  // I2C1_SDA
constexpr std::uint8_t     kBaroAddr    = 0x76U;

// RC receiver pad (USART2_RX, AF7, DMA1_Stream5 Ch4). On the F405-CTR this is the SBUS pad,
// which has a hardware inverter in line (verify on your board revision; classic SBUS needs it).
inline GPIO_TypeDef* const kRcRxPort    = GPIOA;
constexpr std::uint8_t     kRcRxPin     = 3U;  // USART2_RX
constexpr std::uint8_t     kRcRxAf      = 7U;
constexpr bool             kRcPadHasHwInverter = true;

// Quadcopter ESC Motor Outputs S1..S4 (all on GPIOC -> single-port BSRR/IDR DMA bit-bang)
inline GPIO_TypeDef* const kMotorPort   = GPIOC;
constexpr std::uint8_t     kMotorS1Pin  = 6U;  // S1 = PC6
constexpr std::uint8_t     kMotorS2Pin  = 7U;  // S2 = PC7
constexpr std::uint8_t     kMotorS3Pin  = 8U;  // S3 = PC8
constexpr std::uint8_t     kMotorS4Pin  = 9U;  // S4 = PC9
constexpr std::uint8_t     kMotorPoles  = 14U; // 14-pole brushless motors (standard 22xx/23xx)

} // namespace Drone::Boards::MatekF405Ctr::Pins
