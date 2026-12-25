#pragma once

#include "Control/HealthMonitor.h"
#include "Control/MotorManager.h"

namespace Drone
{

/**
 * Applies one HealthMonitor verdict to the motor subsystem. Shared by HealthTask (firmware) and the
 * host simulator so the safety path under test is exactly the code that flies.
 *   - Arm inhibit follows arm_allowed (fail-safe: any doubt => inhibited).
 *   - force_disarm drops the arm gate immediately; the next 8 kHz tick sends DShot 0.
 * Returns true if this call forced a disarm.
 */
inline bool ApplyHealthVerdict(MotorManager& motors, const HealthResult& verdict) noexcept
{
    motors.SetArmInhibit(!verdict.arm_allowed);
    if (verdict.force_disarm)
    {
        motors.SetArmed(false);
        return true;
    }
    return false;
}

} // namespace Drone
