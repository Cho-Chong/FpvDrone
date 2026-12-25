#pragma once

namespace Drone
{

struct LogTaskContext;

void StartBlinkTask(const LogTaskContext& log_ctx, unsigned int priority = 1U) noexcept;

} // namespace Drone
