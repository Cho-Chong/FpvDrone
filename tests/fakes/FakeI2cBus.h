#pragma once

#include <array>
#include <cstdint>
#include <cstring>

#include "Interfaces/II2cBus.h"

namespace Fakes
{

/** Register-file I2C slave modelling a BMP280 (auto-increment reads/writes, NACK injection). */
class FakeBmp280Bus final : public Drone::II2cBus
{
public:
    FakeBmp280Bus() { regs.fill(0); regs[0xD0] = 0x58; }

    bool Init() noexcept override { return true; }

    bool WriteRead(std::uint8_t addr7,
                   std::span<const std::uint8_t> tx,
                   std::span<std::uint8_t> rx) noexcept override
    {
        ++transactions;
        if (nack || addr7 != address) { return false; }
        if (!tx.empty())
        {
            std::uint8_t reg = tx[0];
            for (std::size_t i = 1; i < tx.size(); ++i)
            {
                if (reg == 0xE0 && tx[i] == 0xB6) { ++soft_resets; }
                else { regs[reg] = tx[i]; }
                ++reg;
            }
            if (!rx.empty())
            {
                std::uint8_t r = tx[0];
                for (auto& b : rx) { b = regs[r++]; }
            }
        }
        return true;
    }

    // Loads the Bosch datasheet example trim parameters (25.08 degC / 100653 Pa sample)
    void LoadDatasheetCalibration()
    {
        const std::uint16_t t1 = 27504; const std::int16_t t2 = 26435, t3 = -1000;
        const std::uint16_t p1 = 36477;
        const std::int16_t p[8] = {-10685, 3024, 2855, 140, -7, 15500, -14600, 6000};
        auto put = [&](int off, std::uint16_t v) { regs[0x88 + off] = v & 0xFF; regs[0x88 + off + 1] = v >> 8; };
        put(0, t1); put(2, static_cast<std::uint16_t>(t2)); put(4, static_cast<std::uint16_t>(t3));
        put(6, p1);
        for (int i = 0; i < 8; ++i) { put(8 + 2 * i, static_cast<std::uint16_t>(p[i])); }
    }

    void SetRawAdc(std::int32_t adc_p, std::int32_t adc_t)
    {
        regs[0xF7] = (adc_p >> 12) & 0xFF; regs[0xF8] = (adc_p >> 4) & 0xFF; regs[0xF9] = (adc_p << 4) & 0xF0;
        regs[0xFA] = (adc_t >> 12) & 0xFF; regs[0xFB] = (adc_t >> 4) & 0xFF; regs[0xFC] = (adc_t << 4) & 0xF0;
    }

    std::array<std::uint8_t, 256> regs{};
    std::uint8_t address     = 0x76;
    bool         nack        = false;
    int          transactions = 0;
    int          soft_resets  = 0;
};

} // namespace Fakes
