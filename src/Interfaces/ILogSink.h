#pragma once

#include <cstdint>
#include <span>

namespace Drone
{

class ILogSink
{
public:
    virtual ~ILogSink() = default;

    // Initialize / mount hardware or open log stream
    virtual bool Init() = 0;

    // Write encoded bytes to the sink (called from LogTask, not from 8 kHz ISR)
    virtual bool Write(std::span<const std::uint8_t> data) = 0;

    // Persist buffered data (e.g. FatFs f_sync on SD, flush TX on UART)
    virtual bool Flush() = 0;

    // Cleanly close stream/file (e.g. on disarm)
    virtual void Close() = 0;

    virtual bool IsReady() const = 0;
};

} // namespace Drone
