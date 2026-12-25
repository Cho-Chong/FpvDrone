#pragma once

namespace Drone
{

class ILed
{
public:
    virtual ~ILed() = default;

    virtual void Init() noexcept = 0;
    virtual void Set(bool on) noexcept = 0;
};

} // namespace Drone
