#pragma once

#include <atomic>
#include <cstdint>

#include "Interfaces/IImu.h"

namespace Drone
{

class ISpiDevice;

/**
 * Board- and MCU-agnostic InvenSense MPU-6000 SPI IMU driver (8 kHz gyro, +/-2000 dps, +/-16 g).
 * Talks solely through ISpiDevice& (zero STM32 register dependencies).
 *
 * References:
 *   datasheets/sensors/MPU6000_ProductSpec_PS-MPU-6000A.pdf
 *   datasheets/sensors/MPU6000_RegisterMap_RM-MPU-6000A.pdf
 */
class Mpu6000 final : public IImu
{
public:
    Mpu6000(ISpiDevice& spi, ImuOrientation orientation) noexcept;

    bool Init() noexcept override;
    bool StartSampleDma() noexcept override;
    bool ReadSample(ImuSample& out) noexcept override;
    bool IsHealthy() const noexcept override { return healthy_; }

    std::uint32_t DmaErrorCount() const noexcept { return dma_err_total_; }

private:
    static void OnDmaCompleteThunk(void* ctx, bool ok) noexcept;
    void OnDmaComplete(bool ok) noexcept;

    void WriteReg(std::uint8_t reg, std::uint8_t value) noexcept;
    std::uint8_t ReadReg(std::uint8_t reg) noexcept;
    void ApplyOrientationToFrd(float cx, float cy, float cz, float (&frd)[3]) const noexcept;

    ISpiDevice&        spi_;
    ImuOrientation     orientation_;
    bool               healthy_        = false;
    std::atomic<bool>  sample_ready_{false};
    std::uint32_t      dma_err_streak_ = 0U;
    std::uint32_t      dma_err_total_  = 0U;

    // 1 command byte (0x3B | 0x80) + 14 sensor bytes (ACCEL[6], TEMP[2], GYRO[6])
    // Stored in static SRAM (never CCMRAM) for DMA2 access
    std::uint8_t       dma_tx_buf_[15]{};
    std::uint8_t       dma_rx_buf_[15]{};
};

} // namespace Drone
