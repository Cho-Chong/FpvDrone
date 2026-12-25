#pragma once

#include <cstdint>

namespace Drone
{

/**
 * Generic 512-byte sector block device interface used by FatFs DiskIo.
 * Implemented by SdCardSpi (SPI-mode SD) or future SdCardSdmmc (4-bit SDIO/SDMMC on H7/F7).
 */
class IBlockDevice
{
public:
    virtual ~IBlockDevice() = default;

    virtual bool Init() noexcept = 0;
    virtual bool IsInitialized() const noexcept = 0;

    virtual bool ReadSectors(std::uint8_t* dst, std::uint32_t sector, std::uint32_t count) noexcept = 0;
    virtual bool WriteSectors(const std::uint8_t* src, std::uint32_t sector, std::uint32_t count) noexcept = 0;
    virtual bool Sync() noexcept = 0;
};

} // namespace Drone
