#pragma once

#include <cstddef>
#include <cstdint>

#include "Interfaces/IBlockDevice.h"

namespace Drone
{

class ISpiDevice;

/**
 * MCU- and board-agnostic SD v1 / SD v2 / SDHC SPI-mode block device driver.
 * Talks solely through an injected ISpiDevice& (works on any SPI peripheral / MCU).
 */
class SdCardSpi final : public IBlockDevice
{
public:
    explicit SdCardSpi(ISpiDevice& spi) noexcept;

    bool Init() noexcept override;
    bool IsInitialized() const noexcept override { return initialized_; }

    bool ReadSectors(std::uint8_t* dst, std::uint32_t sector, std::uint32_t count) noexcept override;
    bool WriteSectors(const std::uint8_t* src, std::uint32_t sector, std::uint32_t count) noexcept override;
    bool Sync() noexcept override;

private:
    bool Select() noexcept;
    void Deselect() noexcept;
    bool WaitReady(std::uint32_t timeout_ms) noexcept;
    std::uint8_t SendCmd(std::uint8_t cmd, std::uint32_t arg) noexcept;
    bool ReceiveDataBlock(std::uint8_t* dst, std::size_t len) noexcept;
    bool TransmitDataBlock(const std::uint8_t* src, std::uint8_t token) noexcept;

    ISpiDevice& spi_;
    bool initialized_   = false;
    bool high_capacity_ = false; // true = SDHC/SDXC (block addressing), false = SDSC (byte addressing)
};

} // namespace Drone
