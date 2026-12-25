#pragma once

#include <cstddef>
#include <cstdint>

namespace Drone
{

/**
 * Board- and MCU-agnostic SPI device interface (bus + chip-select + sync/async DMA).
 * Shared across IMU (MPU-6000 / ICM-42688-P), MicroSD (SPI mode), OSD (AT7456E),
 * and external SPI NOR Flash (W25Q128 / W25Q256).
 */
class ISpiDevice
{
public:
    using DmaCompleteCallback = void (*)(void* ctx, bool ok);

    virtual ~ISpiDevice() = default;

    virtual void Init() noexcept = 0;
    virtual void SetSlowClock() noexcept = 0; // Init/config speed (e.g. <= 400 kHz SD / <= 1 MHz IMU)
    virtual void SetFastClock() noexcept = 0; // High-speed data transfer clock

    virtual void CsLow() noexcept = 0;
    virtual void CsHigh() noexcept = 0;

    virtual std::uint8_t TransferByte(std::uint8_t tx) noexcept = 0;

    // Blocking full-duplex DMA transfer (tx_buf or rx_buf may be nullptr for read-only / write-only)
    virtual bool TransferBlockDma(
        const std::uint8_t* tx_buf,
        std::uint8_t* rx_buf,
        std::size_t len) noexcept = 0;

    // Non-blocking async DMA transfer (ideal for 8 kHz bare-metal IMU bursts; callback runs in DMA ISR)
    virtual bool StartTransferDmaAsync(
        const std::uint8_t* tx_buf,
        std::uint8_t* rx_buf,
        std::size_t len,
        DmaCompleteCallback on_complete,
        void* ctx) noexcept
    {
        const bool ok = TransferBlockDma(tx_buf, rx_buf, len);
        if (on_complete != nullptr)
        {
            on_complete(ctx, ok);
        }
        return ok;
    }

    bool ReadBlockDma(std::uint8_t* dst, std::size_t len) noexcept
    {
        return TransferBlockDma(nullptr, dst, len);
    }

    bool WriteBlockDma(const std::uint8_t* src, std::size_t len) noexcept
    {
        return TransferBlockDma(src, nullptr, len);
    }
};

} // namespace Drone
