#pragma once

#include <cstdint>

namespace Drone
{

/**
 * SD / SDHC card protocol driver over SPI3 + DMA1 (Matek F405-CTR MicroSD slot).
 * Backends FatFs diskio (512-byte sector reads/writes).
 */
class SdCardSpi
{
public:
    static SdCardSpi& Instance() noexcept;

    bool Init() noexcept;
    bool IsInitialized() const noexcept { return initialized_; }

    bool ReadSectors(std::uint8_t* dst, std::uint32_t sector, std::uint32_t count) noexcept;
    bool WriteSectors(const std::uint8_t* src, std::uint32_t sector, std::uint32_t count) noexcept;
    bool Sync() noexcept;

private:
    SdCardSpi() = default;

    void Deselect() noexcept;
    bool Select() noexcept;
    bool WaitReady(std::uint32_t timeout_ms) noexcept;
    std::uint8_t SendCmd(std::uint8_t cmd, std::uint32_t arg) noexcept;
    bool ReceiveDataBlock(std::uint8_t* dst, std::size_t len) noexcept;
    bool TransmitDataBlock(const std::uint8_t* src, std::uint8_t token) noexcept;

    bool initialized_ = false;
    bool high_capacity_ = false; // true = SDHC/SDXC block addressing, false = byte addressing
};

} // namespace Drone
