#include "Drivers/Bmp280.h"

#include "Logging/Logger.h"
#include "Platform/PlatformTime.h"

namespace Drone
{

namespace
{
constexpr std::uint8_t kRegCalib    = 0x88U;
constexpr std::uint8_t kRegId       = 0xD0U;
constexpr std::uint8_t kRegReset    = 0xE0U;
constexpr std::uint8_t kRegStatus   = 0xF3U;
constexpr std::uint8_t kRegCtrlMeas = 0xF4U;
constexpr std::uint8_t kRegConfig   = 0xF5U;
constexpr std::uint8_t kRegData     = 0xF7U;

constexpr std::uint8_t kChipIdBmp280 = 0x58U; // 0x56/0x57 = early samples, 0x60 = BME280 (pressure/temp compatible)
constexpr std::uint8_t kResetMagic   = 0xB6U;

// osrs_t x1 (001) | osrs_p x8 (100) | normal mode (11)
constexpr std::uint8_t kCtrlMeasValue = (0x1U << 5U) | (0x4U << 2U) | 0x3U;
// t_sb 0.5 ms (000) | IIR filter coeff 4 (010)
constexpr std::uint8_t kConfigValue   = (0x0U << 5U) | (0x2U << 2U);

constexpr float kMinValidPressurePa = 30000.0f;
constexpr float kMaxValidPressurePa = 110000.0f;

// Compile-time check against the Bosch datasheet worked example (25.08 degC, 100653.27 Pa)
consteval std::int32_t DatasheetTemp()
{
    Bmp280Math::Calib c;
    c.t1 = 27504; c.t2 = 26435; c.t3 = -1000;
    std::int32_t t_fine = 0;
    return Bmp280Math::CompensateTemp(c, 519888, t_fine);
}
consteval std::uint32_t DatasheetPressure()
{
    Bmp280Math::Calib c;
    c.t1 = 27504; c.t2 = 26435; c.t3 = -1000;
    c.p1 = 36477; c.p2 = -10685; c.p3 = 3024; c.p4 = 2855; c.p5 = 140;
    c.p6 = -7;    c.p7 = 15500;  c.p8 = -14600; c.p9 = 6000;
    std::int32_t t_fine = 0;
    (void)Bmp280Math::CompensateTemp(c, 519888, t_fine);
    return Bmp280Math::CompensatePressure(c, 415148, t_fine);
}
static_assert(DatasheetTemp() == 2508, "BMP280 temp != datasheet example (25.08 degC)");
// Integer algorithm yields 100653.25 Pa (datasheet's float reference: 100653.27 Pa); allow +/-0.05 Pa
static_assert(DatasheetPressure() >= 25767236U - 13U && DatasheetPressure() <= 25767236U + 13U,
              "BMP280 pressure != datasheet example (100653.27 Pa)");

std::uint32_t LogTimestampUs() noexcept { return Platform::NowUs(); }
void          DelayMs(std::uint32_t ms) noexcept { Platform::DelayMs(ms); }
} // namespace

bool Bmp280::WriteReg(std::uint8_t reg, std::uint8_t value) noexcept
{
    const std::uint8_t buf[2] = {reg, value};
    return bus_.WriteRead(addr_, buf, {});
}

bool Bmp280::ReadRegs(std::uint8_t reg, std::uint8_t* dst, std::size_t len) noexcept
{
    return bus_.WriteRead(addr_, std::span<const std::uint8_t>(&reg, 1U), std::span<std::uint8_t>(dst, len));
}

bool Bmp280::Init() noexcept
{
    healthy_ = false;
    Logger& log = Logger::Instance();
    log.Info(LogTimestampUs(), "bmp280: init start (I2C1 0x76)");

    if (!bus_.Init())
    {
        log.Error(LogTimestampUs(), "bmp280: I2C bus init failed");
        return false;
    }

    std::uint8_t id = 0U;
    if (!ReadRegs(kRegId, &id, 1U))
    {
        log.Error(LogTimestampUs(), "bmp280: no ACK on I2C1 (check wiring / address)");
        return false;
    }
    if (id != kChipIdBmp280 && id != 0x56U && id != 0x57U && id != 0x60U)
    {
        log.Error(LogTimestampUs(), "bmp280: unexpected chip id");
        return false;
    }

    if (!WriteReg(kRegReset, kResetMagic))
    {
        log.Error(LogTimestampUs(), "bmp280: soft reset write failed");
        return false;
    }
    DelayMs(5U);

    // Wait for NVM calibration copy to finish (status.im_update == 0)
    for (int i = 0; i < 10; ++i)
    {
        std::uint8_t st = 0xFFU;
        if (ReadRegs(kRegStatus, &st, 1U) && (st & 0x01U) == 0U)
        {
            break;
        }
        DelayMs(2U);
    }

    std::uint8_t cal[24] = {};
    if (!ReadRegs(kRegCalib, cal, sizeof(cal)))
    {
        log.Error(LogTimestampUs(), "bmp280: calibration read failed");
        return false;
    }
    calib_ = Bmp280Math::ParseCalib(cal);
    if (calib_.t1 == 0U || calib_.p1 == 0U)
    {
        log.Error(LogTimestampUs(), "bmp280: calibration data invalid (all zero)");
        return false;
    }

    if (!WriteReg(kRegConfig, kConfigValue) || !WriteReg(kRegCtrlMeas, kCtrlMeasValue))
    {
        log.Error(LogTimestampUs(), "bmp280: config write failed");
        return false;
    }

    std::uint8_t rb_cfg = 0U;
    std::uint8_t rb_ctl = 0U;
    if (!ReadRegs(kRegConfig, &rb_cfg, 1U) || !ReadRegs(kRegCtrlMeas, &rb_ctl, 1U)
        || rb_ctl != kCtrlMeasValue || (rb_cfg & 0xFCU) != kConfigValue)
    {
        log.Error(LogTimestampUs(), "bmp280: config readback mismatch");
        return false;
    }

    healthy_ = true;
    log.Info(LogTimestampUs(), "bmp280: ready (normal mode, P x8, T x1, IIR 4)");
    return true;
}

bool Bmp280::Read(BaroRaw& out) noexcept
{
    std::uint8_t d[6] = {};
    if (!ReadRegs(kRegData, d, sizeof(d)))
    {
        healthy_ = false;
        return false;
    }

    const std::int32_t adc_p = (static_cast<std::int32_t>(d[0]) << 12) | (static_cast<std::int32_t>(d[1]) << 4) | (d[2] >> 4);
    const std::int32_t adc_t = (static_cast<std::int32_t>(d[3]) << 12) | (static_cast<std::int32_t>(d[4]) << 4) | (d[5] >> 4);
    if (adc_p == 0x80000 || adc_t == 0x80000)
    {
        return false; // Conversion not yet available ("skipped" output); not a bus failure
    }

    std::int32_t t_fine = 0;
    const std::int32_t t_centi = Bmp280Math::CompensateTemp(calib_, adc_t, t_fine);
    const std::uint32_t p_q8   = Bmp280Math::CompensatePressure(calib_, adc_p, t_fine);

    const float pressure = static_cast<float>(p_q8) / 256.0f;
    if (pressure < kMinValidPressurePa || pressure > kMaxValidPressurePa)
    {
        healthy_ = false;
        return false;
    }

    out.pressure_pa = pressure;
    out.temp_c      = static_cast<float>(t_centi) / 100.0f;
    healthy_        = true;
    return true;
}

} // namespace Drone
