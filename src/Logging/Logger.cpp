#include "Logging/Logger.h"

namespace Drone
{

Logger Logger::instance_;

Logger& Logger::Instance() noexcept
{
    return instance_;
}

} // namespace Drone
