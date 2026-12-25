#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>

#include "Utility/RingBuffer.h"
#include "log.pb.h"

namespace Drone
{

class ILogger
{
public:
    static constexpr std::size_t kBufferCapacity = 64U;

    ILogger() = default;
    virtual ~ILogger() = default;

    // Enqueues a LogPacket into the ring buffer (non-blocking; returns false if full)
    virtual bool Log(const drone_LogPacket& packet)
    {
        return buffer_.Push(packet);
    }

    virtual void SetSeverity(drone_LogSeverity level)
    {
        min_severity_ = level;
    }

    virtual drone_LogSeverity GetSeverity() const
    {
        return min_severity_;
    }

    bool LogText(drone_LogSeverity level, std::uint32_t timestamp_us, std::string_view msg)
    {
        if (level < min_severity_)
        {
            return false;
        }

        drone_LogPacket packet = drone_LogPacket_init_zero;
        packet.timestamp_us = timestamp_us;
        packet.which_payload = drone_LogPacket_text_tag;
        packet.payload.text.severity = level;

        const std::size_t max_len = sizeof(packet.payload.text.message) - 1U;
        const std::size_t copy_len = std::min(msg.size(), max_len);
        std::memcpy(packet.payload.text.message, msg.data(), copy_len);
        packet.payload.text.message[copy_len] = '\0';

        return Log(packet);
    }

    bool Info(std::uint32_t timestamp_us, std::string_view msg)
    {
        return LogText(drone_LogSeverity_LOG_SEVERITY_INFO, timestamp_us, msg);
    }

    bool Warn(std::uint32_t timestamp_us, std::string_view msg)
    {
        return LogText(drone_LogSeverity_LOG_SEVERITY_WARN, timestamp_us, msg);
    }

    bool Error(std::uint32_t timestamp_us, std::string_view msg)
    {
        return LogText(drone_LogSeverity_LOG_SEVERITY_ERROR, timestamp_us, msg);
    }

    bool LogTelemetry(std::uint32_t timestamp_us, const drone_TelemetryFrame& frame)
    {
        drone_LogPacket packet = drone_LogPacket_init_zero;
        packet.timestamp_us = timestamp_us;
        packet.which_payload = drone_LogPacket_telemetry_tag;
        packet.payload.telemetry = frame;

        return Log(packet);
    }

    // Consumer / diagnostics helpers for LogTask
    bool Pop(drone_LogPacket& out) noexcept { return buffer_.Pop(out); }
    std::size_t PendingCount() const noexcept { return buffer_.Size(); }
    std::uint32_t DroppedCount() const noexcept { return buffer_.DroppedCount(); }

protected:
    RingBuffer<drone_LogPacket, kBufferCapacity> buffer_{};
    drone_LogSeverity min_severity_ = drone_LogSeverity_LOG_SEVERITY_INFO;
};

} // namespace Drone
