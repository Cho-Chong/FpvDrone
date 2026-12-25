#pragma once

#include <string>
#include <vector>

#include "Logging/Logger.h"

// The real Logger grants LogTask exclusive consumer access via this friend; tests play LogTask.
namespace Drone::detail
{
struct LogTaskAccess
{
    static void Enable(Logger& l) noexcept { l.Enable(); }
    static const drone_LogPacket* PeekRead(const Logger& l) noexcept { return l.PeekRead(); }
    static void ReleaseRead(Logger& l) noexcept { l.ReleaseRead(); }
};
} // namespace Drone::detail

namespace TestLog
{

inline Drone::Logger& L() { return Drone::Logger::Instance(); }

inline void Enable()
{
    if (!L().IsInitialized()) { Drone::detail::LogTaskAccess::Enable(L()); }
}

// Drains all pending packets, returns text logs as "I:msg" / "W:msg" / "E:msg"
inline std::vector<std::string> Drain()
{
    Enable();
    std::vector<std::string> out;
    while (const drone_LogPacket* p = Drone::detail::LogTaskAccess::PeekRead(L()))
    {
        if (p->which_payload == drone_LogPacket_text_tag)
        {
            const char sev = (p->payload.text.severity == drone_LogSeverity_LOG_SEVERITY_ERROR) ? 'E'
                           : (p->payload.text.severity == drone_LogSeverity_LOG_SEVERITY_WARN)  ? 'W' : 'I';
            out.push_back(std::string(1, sev) + ":" + p->payload.text.message);
        }
        Drone::detail::LogTaskAccess::ReleaseRead(L());
    }
    return out;
}

inline void Clear() { (void)Drain(); }

inline bool Contains(const std::vector<std::string>& logs, const std::string& needle)
{
    for (const auto& s : logs) { if (s.find(needle) != std::string::npos) { return true; } }
    return false;
}

} // namespace TestLog
