#include "Tasks/LogTask.h"

#include <cstdint>

#include "FreeRTOS.h"
#include "task.h"

#include "pb_encode.h"

#include "Interfaces/ILogSink.h"
#include "Logging/Logger.h"

namespace Drone
{

namespace detail
{
struct LogTaskAccess
{
    static void Enable(Logger& logger) noexcept { logger.Enable(); }
    static const drone_LogPacket* PeekRead(const Logger& logger) noexcept { return logger.PeekRead(); }
    static void ReleaseRead(Logger& logger) noexcept { logger.ReleaseRead(); }
};
} // namespace detail

namespace
{
constexpr uint16_t   kLogTaskStackWords = 512U;
constexpr TickType_t kFlushPeriodTicks  = pdMS_TO_TICKS(1000U);
constexpr TickType_t kIdleDelayTicks    = pdMS_TO_TICKS(2U);

void LogTaskEntry(void* param)
{
    auto* ctx = static_cast<LogTaskContext*>(param);
    Logger& logger = Logger::Instance();

    // Priority-fallback sink selection: primary (e.g. USART1) first, else fallback (MicroSD)
    if (ctx->active_sink == nullptr)
    {
        if (ctx->primary_sink != nullptr && ctx->primary_sink->Init())
        {
            ctx->active_sink = ctx->primary_sink;
        }
        else if (ctx->fallback_sink != nullptr && ctx->fallback_sink->Init())
        {
            ctx->active_sink = ctx->fallback_sink;
        }
    }

    std::uint8_t encode_buf[drone_LogPacket_size + 4U]{};
    TickType_t last_flush = xTaskGetTickCount();
    bool dirty = false;

    while (1)
    {
        bool drained_any = false;
        while (const drone_LogPacket* packet = detail::LogTaskAccess::PeekRead(logger))
        {
            drained_any = true;

            if (ctx->active_sink != nullptr && ctx->active_sink->IsReady())
            {
                pb_ostream_t stream = pb_ostream_from_buffer(encode_buf, sizeof(encode_buf));
                if (pb_encode_delimited(&stream, drone_LogPacket_fields, packet))
                {
                    if (ctx->active_sink->Write({encode_buf, stream.bytes_written}))
                    {
                        dirty = true;
                    }
                }
            }

            detail::LogTaskAccess::ReleaseRead(logger);
        }

        // Periodically flush active sink (~1 Hz) so FAT32 file size stays persisted
        const TickType_t now = xTaskGetTickCount();
        if (dirty && (now - last_flush) >= kFlushPeriodTicks)
        {
            if (ctx->active_sink != nullptr && ctx->active_sink->IsReady())
            {
                (void)ctx->active_sink->Flush();
            }
            dirty = false;
            last_flush = now;
        }

        if (!drained_any)
        {
            vTaskDelay(kIdleDelayTicks);
        }
    }
}
} // namespace

void StartLogTask(LogTaskContext& ctx, unsigned int priority) noexcept
{
    // Construct & enable Logger singleton before any task or ISR runs
    detail::LogTaskAccess::Enable(Logger::Instance());

    xTaskCreate(
        LogTaskEntry,
        "LogTask",
        kLogTaskStackWords,
        &ctx,
        static_cast<UBaseType_t>(priority),
        nullptr);
}

} // namespace Drone
