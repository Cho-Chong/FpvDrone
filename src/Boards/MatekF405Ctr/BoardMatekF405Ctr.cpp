#include "Boards/Board.h"

#include "stm32f4xx.h"

#include "Boards/MatekF405Ctr/PinMap.h"
#include "Control/MotorManager.h"
#include "Drivers/Bmp280.h"
#include "Drivers/CrsfParser.h"
#include "Drivers/SbusParser.h"
#include "Drivers/Mpu6000.h"
#include "Drivers/SdCardSpi.h"
#include "Hal/Stm32f4/AdcPowerSense.h"
#include "Hal/Stm32f4/BitbangDShot.h"
#include "Hal/Stm32f4/ExtiTrigger.h"
#include "Hal/Stm32f4/GpioLed.h"
#include "Hal/Stm32f4/I2c1.h"
#include "Hal/Stm32f4/Spi1Dma.h"
#include "Hal/Stm32f4/Spi3Dma.h"
#include "Hal/Stm32f4/UartRxDma.h"
#include "Hal/Stm32f4/SystemClock.h"
#include "Logging/FatFsDisk.h"
#include "Logging/SdLogSink.h"
#include "Sensors/BaroManager.h"
#include "Sensors/ImuManager.h"
#include "Sensors/RcManager.h"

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

const Hal::Stm32f4::AdcPowerConfig kPowerConfig{
    {Pins::kVbatPort, Pins::kVbatPin, Pins::kVbatAdcCh},
    {Pins::kCurrPort, Pins::kCurrPin, Pins::kCurrAdcCh},
    {Pins::kRssiPort, Pins::kRssiPin, Pins::kRssiAdcCh},
    3.3f,   // Vref (V)
    11.0f,  // VBAT 1K:10K divider ratio (verify with multimeter)
    55.87f, // Current sensor (~17.9 mV/A, Betaflight scale 179)
    0.0f
};

// Note: BLHeli_32 >= 32.7 / Bluejay / AM32 support Bidirectional DShot600 (true).
// Flip to false for legacy unidirectional idle-LOW DShot600 if ESC firmware is < 32.7.
constexpr bool kEnableBidirectionalDShot = true;

const Hal::Stm32f4::BitbangDShotConfig kMotorDShotConfig{
    Pins::kMotorPort,
    {Pins::kMotorS1Pin, Pins::kMotorS2Pin, Pins::kMotorS3Pin, Pins::kMotorS4Pin},
    kEnableBidirectionalDShot,
    Pins::kMotorPoles
};

Hal::Stm32f4::GpioLed       g_status_led{Pins::kBlueLedPort, Pins::kBlueLedPin, true};
Hal::Stm32f4::Spi3Dma       g_sd_spi{kSdSpiConfig};
SdCardSpi                   g_sd_card{g_sd_spi};
SdLogSink                   g_sd_sink;

Hal::Stm32f4::Spi1Dma       g_imu_spi{kImuSpiConfig};
Mpu6000                     g_imu0{g_imu_spi, ImuOrientation::Cw270};
ImuManager                  g_imu_manager;
Hal::Stm32f4::AdcPowerSense g_power_sense{kPowerConfig};

const Hal::Stm32f4::I2c1Config kBaroI2cConfig{
    Pins::kBaroSclPort, Pins::kBaroSclPin, Pins::kBaroSdaPort, Pins::kBaroSdaPin};
Hal::Stm32f4::I2c1          g_baro_i2c{kBaroI2cConfig};
Bmp280                      g_baro0{g_baro_i2c, Pins::kBaroAddr};
BaroManager                 g_baro_manager;

// RC receiver. Swap protocol with ONE line: true = CRSF/ELRS (420k 8N1, normal-polarity pad),
// false = SBUS (100k 8E2, inverted pad). CRSF on this SBUS pad is rejected at boot (pad has an inverter)
// -> wire CRSF to a normal UART pad and add its UartRxConfig below.
constexpr bool kUseCrsf = false;

const Hal::Stm32f4::UartRxConfig kRcUartConfig{
    USART2, Pins::kRcRxPort, Pins::kRcRxPin, Pins::kRcRxAf,
    DMA1, DMA1_Stream5, 5U, 4U, Pins::kRcPadHasHwInverter};
Hal::Stm32f4::UartRxDma     g_rc_uart{kRcUartConfig};
SbusParser                  g_sbus_parser;
CrsfParser                  g_crsf_parser;
RcManager                   g_rc_manager;
Hal::Stm32f4::BitbangDShot  g_motor_dshot{kMotorDShotConfig};
MotorManager                g_motor_manager{g_motor_dshot};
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
    (void)g_baro_manager.Register(&g_baro0);
    (void)g_rc_manager.Register(&g_rc_uart, kUseCrsf ? static_cast<IRcParser*>(&g_crsf_parser)
                                                     : static_cast<IRcParser*>(&g_sbus_parser));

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

RcManager& Rc() noexcept
{
    return g_rc_manager;
}

BaroManager& Baro() noexcept
{
    return g_baro_manager;
}

IPowerSense& PowerSense() noexcept
{
    return g_power_sense;
}

MotorManager& Motors() noexcept
{
    return g_motor_manager;
}

ILogSink* PrimaryLogSink() noexcept
{
    return nullptr; // Wire UartLogSink (USART1) here once enabled
}

ILogSink* FallbackLogSink() noexcept
{
    return &g_sd_sink;
}

void StartFastLoopTrigger(FastLoopCallback callback) noexcept
{
    // Sync 8 kHz control loop directly to MPU-6000 Data Ready rising edge on PC3 (EXTI3)
    Hal::Stm32f4::StartExti3Trigger(Pins::kImuExtiPort, callback);
}

} // namespace Drone::Board
