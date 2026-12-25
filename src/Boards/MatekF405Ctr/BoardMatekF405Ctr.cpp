#include "Boards/Board.h"

#include "stm32f4xx.h"

#include "Boards/MatekF405Ctr/PinMap.h"
#include "Drivers/Mpu6000.h"
#include "Drivers/SdCardSpi.h"
#include "Hal/Stm32f4/FastLoopTimer.h"
#include "Hal/Stm32f4/GpioLed.h"
#include "Hal/Stm32f4/Spi1Dma.h"
#include "Hal/Stm32f4/Spi3Dma.h"
#include "Hal/Stm32f4/SystemClock.h"
#include "Logging/FatFsDisk.h"
#include "Logging/SdLogSink.h"
#include "Sensors/ImuManager.h"

namespace Drone::Board
{

namespace
{
namespace Pins = Drone::Boards::MatekF405Ctr::Pins;

const Hal::Stm32f4::Spi3Config kSdSpiConfig{
    Pins::kSdSckPort,
    Pins::kSdSckPin,
    Pins::kSdMisoPort,
    Pins::kSdMisoPin,
    Pins::kSdMosiPort,
    Pins::kSdMosiPin,
    Pins::kSdCsPort,
    Pins::kSdCsPin,
    true // Enable internal pull-up on MISO
};

const Hal::Stm32f4::Spi1Config kImuSpiConfig{
    Pins::kImuSckPort,
    Pins::kImuSckPin,
    Pins::kImuMisoPort,
    Pins::kImuMisoPin,
    Pins::kImuMosiPort,
    Pins::kImuMosiPin,
    Pins::kImuCsPort,
    Pins::kImuCsPin,
    false,
    true // SPI Mode 3 (CPOL=1, CPHA=1)
};

Hal::Stm32f4::GpioLed g_status_led{Pins::kBlueLedPort, Pins::kBlueLedPin, true};
Hal::Stm32f4::Spi3Dma g_sd_spi{kSdSpiConfig};
SdCardSpi             g_sd_card{g_sd_spi};
SdLogSink             g_sd_sink;

Hal::Stm32f4::Spi1Dma g_imu_spi{kImuSpiConfig};
Mpu6000               g_imu0{g_imu_spi, ImuOrientation::Cw270};
ImuManager            g_imu_manager;
} // namespace

bool InitHardware() noexcept
{
    // 1. Bring up 8 MHz HSE -> 168 MHz PLL (syncs SystemCoreClock for SysTick & TIM7)
    const bool pll_ok = Hal::Stm32f4::InitSystemClock168MHz();

    // 2. All 4 NVIC bits assigned to preemption priority (Priority Group 4, required by FreeRTOS)
    NVIC_SetPriorityGrouping(0U);

    // 3. Init status LED, register SPI3 MicroSD with FatFs DiskIo, and register MPU-6000 IMU
    g_status_led.Init();
    DiskIo::RegisterBlockDevice(&g_sd_card);
    (void)g_imu_manager.RegisterImu(&g_imu0);

    return pll_ok;
}

std::uint32_t SystemClockHz() noexcept
{
    return SystemCoreClock;
}

ILed& StatusLed() noexcept
{
    return g_status_led;
}

ImuManager& Imu() noexcept
{
    return g_imu_manager;
}

ILogSink* PrimaryLogSink() noexcept
{
    return nullptr; // Wire UartLogSink (USART1) here once enabled
}

ILogSink* FallbackLogSink() noexcept
{
    return &g_sd_sink;
}

void StartFastLoopTimer(std::uint32_t freq_hz, FastLoopCallback callback) noexcept
{
    Hal::Stm32f4::StartFastLoopTimerTim7(freq_hz, callback);
}

} // namespace Drone::Board
