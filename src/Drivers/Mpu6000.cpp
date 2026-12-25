#include "Drivers/Mpu6000.h"

#include <cstring>

#include "FreeRTOS.h"
#include "task.h"

#include "Boards/Board.h"
#include "Drivers/Mpu6000Regs.h"
#include "Interfaces/ISpiDevice.h"
#include "Logging/Logger.h"

namespace Drone
{

namespace
{
constexpr std::uint32_t kMaxConsecutiveDmaErrors = 10U;

std::uint32_t GetLogTimestampUs() noexcept
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        return static_cast<std::uint32_t>(xTaskGetTickCount()) * 1000U;
    }
    return 0U;
}

void DelayMs(std::uint32_t ms) noexcept
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        vTaskDelay(pdMS_TO_TICKS(ms));
        return;
    }

    // Pre-scheduler conservative busy-wait calibrated from SystemClockHz (~4 cycles/iter)
    const std::uint32_t iters_per_ms = Board::SystemClockHz() / 4000U;
    for (std::uint32_t m = 0U; m < ms; ++m)
    {
        for (std::uint32_t i = 0U; i < iters_per_ms; ++i)
        {
            asm volatile("nop");
        }
    }
}

void ShortCsDelay() noexcept
{
    // Ensures >= 500 ns CS high time between back-to-back slow SPI register writes at 168 MHz
    for (std::uint32_t i = 0U; i < 64U; ++i)
    {
        asm volatile("nop");
    }
}

char HexNibble(std::uint8_t v) noexcept
{
    v &= 0x0FU;
    return static_cast<char>(v < 10U ? ('0' + v) : ('A' + (v - 10U)));
}

void LogRegHex(drone_LogSeverity sev, const char* prefix, std::uint8_t val) noexcept
{
    char buf[96];
    std::size_t n = 0U;
    while (prefix[n] != '\0' && n < (sizeof(buf) - 6U))
    {
        buf[n] = prefix[n];
        ++n;
    }
    buf[n++] = '0';
    buf[n++] = 'x';
    buf[n++] = HexNibble(static_cast<std::uint8_t>(val >> 4U));
    buf[n++] = HexNibble(val);
    buf[n]   = '\0';

    Logger::Instance().LogText(sev, GetLogTimestampUs(), {buf, n});
}

std::int16_t ReadBe16(const std::uint8_t* p) noexcept
{
    return static_cast<std::int16_t>((static_cast<std::uint16_t>(p[0]) << 8U) | p[1]);
}
} // namespace

Mpu6000::Mpu6000(ISpiDevice& spi, ImuOrientation orientation) noexcept
    : spi_(spi)
    , orientation_(orientation)
{
    dma_tx_buf_[0] = Mpu6000Reg::kAccelXoutH | Mpu6000Reg::kReadFlag;
}

void Mpu6000::WriteReg(std::uint8_t reg, std::uint8_t value) noexcept
{
    spi_.CsLow();
    (void)spi_.TransferByte(static_cast<std::uint8_t>(reg & 0x7FU));
    (void)spi_.TransferByte(value);
    spi_.CsHigh();
    ShortCsDelay();
}

std::uint8_t Mpu6000::ReadReg(std::uint8_t reg) noexcept
{
    spi_.CsLow();
    (void)spi_.TransferByte(static_cast<std::uint8_t>(reg | Mpu6000Reg::kReadFlag));
    const std::uint8_t val = spi_.TransferByte(0x00U);
    spi_.CsHigh();
    ShortCsDelay();
    return val;
}

bool Mpu6000::Init() noexcept
{
    auto& log = Logger::Instance();
    log.Info(GetLogTimestampUs(), "mpu6000: init start (SPI slow <=1MHz)");

    healthy_        = false;
    dma_err_streak_ = 0U;
    sample_ready_.store(false, std::memory_order_relaxed);

    spi_.Init();
    spi_.SetSlowClock();

    // 1. Power-up wait (PS-MPU-6000A 6.3: 20-100 ms start-up time for register R/W)
    DelayMs(50U);

    // 2. SPI reset sequence (RM-MPU-6000A Rev 4.2 4.27 & 4.30):
    //    DEVICE_RESET -> wait 100 ms -> SIGNAL_PATH_RESET -> wait 100 ms
    WriteReg(Mpu6000Reg::kPwrMgmt1, Mpu6000Reg::kPwrMgmt1DeviceReset);
    DelayMs(100U);

    WriteReg(Mpu6000Reg::kSignalPathReset, Mpu6000Reg::kSignalPathResetAll);
    DelayMs(100U);

    // 3. Disable primary I2C interface immediately after reset (PS-MPU-6000A 9.1)
    WriteReg(Mpu6000Reg::kUserCtrl, Mpu6000Reg::kUserCtrlI2cIfDis);
    DelayMs(1U);

    // 4. Wake from sleep & select Z-gyro PLL clock reference (RM-MPU-6000A 4.30; 1-10 ms settle)
    WriteReg(Mpu6000Reg::kPwrMgmt1, Mpu6000Reg::kPwrMgmt1ClkPllZGyro);
    DelayMs(15U);

    // 5. Verify WHO_AM_I == 0x68 (RM-MPU-6000A 4.34)
    const std::uint8_t who_am_i = ReadReg(Mpu6000Reg::kWhoAmI);
    if (who_am_i != Mpu6000Reg::kWhoAmIExpected)
    {
        LogRegHex(drone_LogSeverity_LOG_SEVERITY_ERROR, "mpu6000: WHO_AM_I mismatch, got=", who_am_i);
        return false;
    }
    LogRegHex(drone_LogSeverity_LOG_SEVERITY_INFO, "mpu6000: WHO_AM_I ok=", who_am_i);

    // 6. Configure 8 kHz gyro rate (DLPF=0, SMPLRT_DIV=0), +/-2000 dps, +/-16 g, DRDY INT
    WriteReg(Mpu6000Reg::kSmplrtDiv,   0x00U);
    WriteReg(Mpu6000Reg::kConfig,      Mpu6000Reg::kConfigDlpf256Hz);
    WriteReg(Mpu6000Reg::kGyroConfig,  Mpu6000Reg::kGyroConfigFs2000Dps);
    WriteReg(Mpu6000Reg::kAccelConfig, Mpu6000Reg::kAccelConfigFs16G);
    WriteReg(Mpu6000Reg::kIntPinCfg,   Mpu6000Reg::kIntPinCfgClearAnyRd);
    WriteReg(Mpu6000Reg::kIntEnable,   Mpu6000Reg::kIntEnableDataRdy);
    DelayMs(1U);

    // 7. Read back critical registers to verify SPI writes took effect cleanly
    const std::uint8_t pwr   = ReadReg(Mpu6000Reg::kPwrMgmt1);
    const std::uint8_t gyro  = ReadReg(Mpu6000Reg::kGyroConfig);
    const std::uint8_t accel = ReadReg(Mpu6000Reg::kAccelConfig);
    if (pwr != Mpu6000Reg::kPwrMgmt1ClkPllZGyro)
    {
        LogRegHex(drone_LogSeverity_LOG_SEVERITY_ERROR, "mpu6000: PWR_MGMT_1 verify fail, got=", pwr);
        return false;
    }
    if (gyro != Mpu6000Reg::kGyroConfigFs2000Dps)
    {
        LogRegHex(drone_LogSeverity_LOG_SEVERITY_ERROR, "mpu6000: GYRO_CONFIG verify fail, got=", gyro);
        return false;
    }
    if (accel != Mpu6000Reg::kAccelConfigFs16G)
    {
        LogRegHex(drone_LogSeverity_LOG_SEVERITY_ERROR, "mpu6000: ACCEL_CONFIG verify fail, got=", accel);
        return false;
    }

    // 8. Switch SPI to high-speed sensor-read clock (10.5 MHz @ 84 MHz APB2; spec <= 20 MHz)
    spi_.SetFastClock();
    healthy_ = true;

    log.Info(GetLogTimestampUs(), "mpu6000: ready (8kHz, +-2000dps, +-16g, fast SPI)");
    return true;
}

bool Mpu6000::StartSampleDma() noexcept
{
    if (!healthy_)
    {
        return false;
    }

    spi_.CsLow();
    if (!spi_.StartTransferDmaAsync(dma_tx_buf_, dma_rx_buf_, sizeof(dma_tx_buf_), OnDmaCompleteThunk, this))
    {
        spi_.CsHigh();
        ++dma_err_total_;
        return false;
    }
    return true;
}

void Mpu6000::OnDmaCompleteThunk(void* ctx, bool ok) noexcept
{
    if (ctx != nullptr)
    {
        static_cast<Mpu6000*>(ctx)->OnDmaComplete(ok);
    }
}

void Mpu6000::OnDmaComplete(bool ok) noexcept
{
    spi_.CsHigh();

    if (ok)
    {
        dma_err_streak_ = 0U;
        sample_ready_.store(true, std::memory_order_release);
    }
    else
    {
        ++dma_err_total_;
        ++dma_err_streak_;
        if (dma_err_streak_ >= kMaxConsecutiveDmaErrors)
        {
            healthy_ = false;
        }
    }
}

void Mpu6000::ApplyOrientationToFrd(float cx, float cy, float cz, float (&frd)[3]) const noexcept
{
    // 1. Rotate chip-frame (X-right, Y-fwd, Z-up) into board-aligned frame
    float rx = cx;
    float ry = cy;
    float rz = cz;

    switch (orientation_)
    {
        case ImuOrientation::Cw0:       rx =  cx; ry =  cy; rz =  cz; break;
        case ImuOrientation::Cw90:      rx =  cy; ry = -cx; rz =  cz; break;
        case ImuOrientation::Cw180:     rx = -cx; ry = -cy; rz =  cz; break;
        case ImuOrientation::Cw270:     rx = -cy; ry =  cx; rz =  cz; break;
        case ImuOrientation::Cw0Flip:   rx = -cx; ry =  cy; rz = -cz; break;
        case ImuOrientation::Cw90Flip:  rx =  cy; ry =  cx; rz = -cz; break;
        case ImuOrientation::Cw180Flip: rx =  cx; ry = -cy; rz = -cz; break;
        case ImuOrientation::Cw270Flip: rx = -cy; ry = -cx; rz = -cz; break;
    }

    // 2. Right-handed transform from Z-up board frame (X-right, Y-fwd, Z-up)
    //    to FRD body frame (X-fwd, Y-right, Z-down): resting flat gives accel_z ~= -9.81 m/s^2
    frd[0] =  ry;
    frd[1] =  rx;
    frd[2] = -rz;
}

bool Mpu6000::ReadSample(ImuSample& out) noexcept
{
    if (!healthy_ || !sample_ready_.exchange(false, std::memory_order_acquire))
    {
        out.valid = false;
        return false;
    }

    // Unpack 14-byte big-endian sensor burst (dma_rx_buf_[0] is dummy command echo)
    const float ax = static_cast<float>(ReadBe16(&dma_rx_buf_[1]))  * Mpu6000Reg::kAccelScaleMps2;
    const float ay = static_cast<float>(ReadBe16(&dma_rx_buf_[3]))  * Mpu6000Reg::kAccelScaleMps2;
    const float az = static_cast<float>(ReadBe16(&dma_rx_buf_[5]))  * Mpu6000Reg::kAccelScaleMps2;
    const float tr = static_cast<float>(ReadBe16(&dma_rx_buf_[7]));
    const float gx = static_cast<float>(ReadBe16(&dma_rx_buf_[9]))  * Mpu6000Reg::kGyroScaleRadS;
    const float gy = static_cast<float>(ReadBe16(&dma_rx_buf_[11])) * Mpu6000Reg::kGyroScaleRadS;
    const float gz = static_cast<float>(ReadBe16(&dma_rx_buf_[13])) * Mpu6000Reg::kGyroScaleRadS;

    ApplyOrientationToFrd(ax, ay, az, out.accel_mps2);
    ApplyOrientationToFrd(gx, gy, gz, out.gyro_rads);
    out.temp_c = (tr / Mpu6000Reg::kTempLsbPerDegC) + Mpu6000Reg::kTempOffsetDegC;
    out.valid  = true;
    return true;
}

} // namespace Drone
