#include "Platform/PlatformTime.h"

// Host fake: virtual time. DelayMs advances the virtual clock instead of sleeping.
namespace Drone::Platform
{
namespace
{
std::uint32_t g_now_us = 0U;
}

std::uint32_t NowUs() noexcept { return g_now_us; }
void DelayMs(std::uint32_t ms) noexcept { g_now_us += ms * 1000U; }

} // namespace Drone::Platform
