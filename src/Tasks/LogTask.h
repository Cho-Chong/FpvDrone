#pragma once

namespace Drone
{

class ILogSink;

struct LogTaskContext
{
    ILogSink* primary_sink  = nullptr; // 1st choice (e.g., UartLogSink once enabled)
    ILogSink* fallback_sink = nullptr; // 2nd choice (e.g., SdLogSink)
    ILogSink* active_sink   = nullptr; // Set by LogTask once Init() succeeds
};

// Enables Logger::Instance() and starts the background FreeRTOS LogTask
void StartLogTask(LogTaskContext& ctx, unsigned int priority = 1U) noexcept;

} // namespace Drone
