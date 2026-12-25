#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string_view>

#include "Utility/RingBuffer.h"
#include "log.pb.h"

namespace Drone
{

namespace detail
{
struct LogTaskAccess;
}

/**
 * Concrete singleton logger backed by a lock-free Vyukov MPSC RingBuffer.
 *
 * - Safe to call from multiple FreeRTOS tasks and the 8 kHz bare-metal TIM7 ISR.
 * - Inactive until StartLogTask() enables it (all logging calls safely return false before init).
 * - Only LogTask can consume slots (PeekRead / ReleaseRead) via LogTaskAccess.
 */
class Logger
{
public:
    static constexpr std::size_t kBufferCapacity = 64U;
    using BufferType  = RingBuffer<drone_LogPacket, kBufferCapacity>;
    using WriteHandle = BufferType::WriteHandle;

    static Logger& Instance() noexcept;

    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    bool IsInitialized() const noexcept
    {
        return initialized_.load(std::memory_order_acquire);
    }

    void SetSeverity(drone_LogSeverity level) noexcept
    {
        min_severity_.store(level, std::memory_order_relaxed);
    }

    drone_LogSeverity GetSeverity() const noexcept
    {
        return min_severity_.load(std::memory_order_relaxed);
    }

    // Zero-copy in-place text logging directly into a claimed ring-buffer slot
    bool LogText(drone_LogSeverity level, std::uint32_t timestamp_us, std::string_view msg) noexcept
    {
        if (!IsInitialized() || level < GetSeverity())
        {
            return false;
        }

        const WriteHandle slot = buffer_.ClaimWrite();
        if (!slot)
        {
            return false;
        }

        drone_LogPacket& packet = *slot.data;
        packet.timestamp_us = timestamp_us;
        packet.which_payload = drone_LogPacket_text_tag;
        packet.payload.text.severity = level;

        const std::size_t max_len = sizeof(packet.payload.text.message) - 1U;
        const std::size_t copy_len = std::min(msg.size(), max_len);
        std::memcpy(packet.payload.text.message, msg.data(), copy_len);
        packet.payload.text.message[copy_len] = '\0';

        buffer_.CommitWrite(slot);
        return true;
    }

    bool Info(std::uint32_t timestamp_us, std::string_view msg) noexcept
    {
        return LogText(drone_LogSeverity_LOG_SEVERITY_INFO, timestamp_us, msg);
    }

    bool Warn(std::uint32_t timestamp_us, std::string_view msg) noexcept
    {
        return LogText(drone_LogSeverity_LOG_SEVERITY_WARN, timestamp_us, msg);
    }

    bool Error(std::uint32_t timestamp_us, std::string_view msg) noexcept
    {
        return LogText(drone_LogSeverity_LOG_SEVERITY_ERROR, timestamp_us, msg);
    }

    // Copies only the TelemetryFrame directly into a claimed slot
    bool LogTelemetry(std::uint32_t timestamp_us, const drone_TelemetryFrame& frame) noexcept
    {
        if (!IsInitialized())
        {
            return false;
        }

        const WriteHandle slot = buffer_.ClaimWrite();
        if (!slot)
        {
            return false;
        }

        drone_LogPacket& packet = *slot.data;
        packet.timestamp_us = timestamp_us;
        packet.which_payload = drone_LogPacket_telemetry_tag;
        packet.payload.telemetry = frame;

        buffer_.CommitWrite(slot);
        return true;
    }

    // Fully zero-copy telemetry logging: caller populates TelemetryFrame directly in-place
    template <typename FillFn>
    bool EmplaceTelemetry(std::uint32_t timestamp_us, FillFn&& fill) noexcept
    {
        if (!IsInitialized())
        {
            return false;
        }

        const WriteHandle slot = buffer_.ClaimWrite();
        if (!slot)
        {
            return false;
        }

        drone_LogPacket& packet = *slot.data;
        packet.timestamp_us = timestamp_us;
        packet.which_payload = drone_LogPacket_telemetry_tag;
        packet.payload.telemetry = drone_TelemetryFrame_init_zero;
        fill(packet.payload.telemetry);

        buffer_.CommitWrite(slot);
        return true;
    }

    std::size_t PendingCount() const noexcept { return buffer_.Size(); }
    std::uint32_t DroppedCount() const noexcept { return buffer_.DroppedCount(); }

private:
    friend struct detail::LogTaskAccess;

    Logger() noexcept = default;

    void Enable() noexcept { initialized_.store(true, std::memory_order_release); }
    const drone_LogPacket* PeekRead() const noexcept { return buffer_.PeekRead(); }
    void ReleaseRead() noexcept { buffer_.ReleaseRead(); }

    static Logger instance_;

    BufferType buffer_{};
    std::atomic<drone_LogSeverity> min_severity_{drone_LogSeverity_LOG_SEVERITY_INFO};
    std::atomic<bool> initialized_{false};
};

} // namespace Drone
