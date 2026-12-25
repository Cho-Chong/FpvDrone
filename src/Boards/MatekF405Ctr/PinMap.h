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

} // namespace Drone::Boards::MatekF405Ctr::Pins
