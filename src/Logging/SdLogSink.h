#pragma once

#include <cstdint>
#include <span>
#include <string_view>

#include "Interfaces/ILogSink.h"
#include "ff.h"

namespace Drone
{

/**
 * FatFs-backed MicroSD log sink (writes nanopb byte streams to LOGxxx.BIN).
 *
 * Expects FatFs low-level diskio (SPI3: PB3/4/5, CS=PC1) to be implemented.
 * All methods are intended to be called from LogTask (FreeRTOS low priority),
 * never from the 8 kHz bare-metal ISR.
 */
class SdLogSink final : public ILogSink
{
public:
    SdLogSink() = default;
    ~SdLogSink() override;

    SdLogSink(const SdLogSink&) = delete;
    SdLogSink& operator=(const SdLogSink&) = delete;

    // Mounts FAT32 volume and opens next available LOG000.BIN..LOG999.BIN
    bool Init() override;

    // Opens a fresh numbered log file on an already-mounted card (e.g. on Arm)
    bool OpenNextFile();

    bool Write(std::span<const std::uint8_t> data) override;
    bool Flush() override;
    void Close() override;
    bool IsReady() const override { return mounted_ && file_open_; }

    bool IsMounted() const { return mounted_; }
    std::string_view CurrentFilename() const { return file_open_ ? std::string_view{filename_} : std::string_view{}; }

private:
    static void FormatLogFilename(std::uint16_t index, char (&out)[13]) noexcept;

    FATFS fs_{};
    FIL file_{};
    char filename_[13]{}; // "LOG000.BIN\0" (8.3 FAT format, no LFN needed)
    bool mounted_ = false;
    bool file_open_ = false;
};

} // namespace Drone
