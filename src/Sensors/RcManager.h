#pragma once

#include <cstdint>

#include "Interfaces/IRcParser.h"
#include "Interfaces/IRxByteSource.h"
#include "Utility/SeqLock.h"

namespace Drone
{

/**
 * Maps receiver channel indices (0..15) to logical flight axes and switches.
 * Default follows Betaflight AETR1234 (CH1=Roll, CH2=Pitch, CH3=Throttle, CH4=Yaw, CH5=AUX1 Arm).
 */
struct RcChannelMap
{
    std::uint8_t  roll             = 0U;
    std::uint8_t  pitch            = 1U;
    std::uint8_t  throttle         = 2U;
    std::uint8_t  yaw              = 3U;
    std::uint8_t  arm_aux          = 4U;
    std::uint16_t center_us        = 1500U;
    std::uint16_t min_us           = 1000U;
    std::uint16_t max_us           = 2000U;
    std::uint16_t deadband_us      = 10U;
    std::uint16_t arm_threshold_us = 1700U;
};

/**
 * Normalized, failsafe-safe pilot command consumed by the 8 kHz control loop.
 * When link is missing or in failsafe, valid=false, arm_switch=false, and all axes are 0.
 */
struct RcCommand
{
    float roll       = 0.0f; // [-1.0, +1.0] (right positive)
    float pitch      = 0.0f; // [-1.0, +1.0] (nose up positive)
    float yaw        = 0.0f; // [-1.0, +1.0] (clockwise positive)
    float throttle   = 0.0f; // [ 0.0,  1.0]
    bool  arm_switch = false;
    bool  valid      = false;
};

/**
 * RC receiver frontend: owns (byte source, protocol parser), publishes the latest validated
 * RcFrame through a lock-free slot readable from the 8 kHz control loop, and tracks link health.
 *
 * Swapping SBUS <-> CRSF (or iBUS, F.Port...) is a one-line board change: pass a different parser.
 * The parser's RequiredSerial() configures the UART; the board's byte source verifies it can
 * deliver the required wire polarity (e.g., SBUS needs an inverter pad, CRSF a normal pad).
 */
class RcManager
{
public:
    static constexpr std::uint32_t kLinkTimeoutMs = 250U;

    RcManager() noexcept = default;

    bool Register(IRxByteSource* source, IRcParser* parser) noexcept
    {
        if (source_ != nullptr || source == nullptr || parser == nullptr) { return false; }
        source_ = source;
        parser_ = parser;
        return true;
    }

    bool Init() noexcept;

    // Task context (~500 Hz): drains the UART DMA ring, parses, publishes frames
    void Update(std::uint32_t now_ms) noexcept;

    // Wait-free; safe from the 8 kHz ISR
    bool GetLatest(RcFrame& out) const noexcept { return latest_.Read(out); }

    // Wait-free; converts latest RcFrame -> normalized RcCommand (zeroed with valid=false on failsafe)
    bool GetCommand(RcCommand& out) const noexcept;

    void SetChannelMap(const RcChannelMap& map) noexcept { map_ = map; }
    const RcChannelMap& ChannelMap() const noexcept { return map_; }

    // True if a frame arrived within kLinkTimeoutMs and the receiver is not in failsafe
    bool LinkOk(std::uint32_t now_ms) const noexcept;

    bool IsPresent() const noexcept { return present_; }
    std::uint32_t FrameCount() const noexcept { return frame_count_; }

private:
    IRxByteSource*   source_ = nullptr;
    IRcParser*       parser_ = nullptr;
    bool             present_ = false;
    std::uint32_t    frame_count_ = 0U;
    RcChannelMap     map_{};
    SeqLock<RcFrame> latest_;
};

} // namespace Drone
