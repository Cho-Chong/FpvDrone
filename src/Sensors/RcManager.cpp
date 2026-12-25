#include "Sensors/RcManager.h"

#include <algorithm>
#include <array>
#include <span>
#include <string_view>

#include "Drivers/CrsfParser.h"
#include "Drivers/SbusParser.h"
#include "Logging/Logger.h"

namespace Drone
{

namespace
{
// ---- Compile-time protocol round-trip self-tests ----
constexpr std::array<std::uint16_t, kRcChannelCount> TestChannelsUs() noexcept
{
    return {1000, 1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800, 1900, 2000, 1500, 1500, 1500, 1500, 1234};
}

constexpr bool NearUs(std::uint16_t a, std::uint16_t b) noexcept
{
    return (a > b ? a - b : b - a) <= 2;
}

constexpr bool ChannelsMatch(const RcFrame& f) noexcept
{
    const auto expect = TestChannelsUs();
    for (std::size_t i = 0U; i < kRcChannelCount; ++i)
    {
        if (!NearUs(f.channels_us[i], expect[i])) { return false; }
    }
    return true;
}

constexpr std::array<std::uint16_t, kRcChannelCount> TestTicks() noexcept
{
    std::array<std::uint16_t, kRcChannelCount> t{};
    const auto us = TestChannelsUs();
    for (std::size_t i = 0U; i < kRcChannelCount; ++i) { t[i] = RcPacking::UsToTicks(us[i]); }
    return t;
}

consteval bool VerifySbus()
{
    std::array<std::uint8_t, 25> frame{};
    frame[0] = 0x0FU;
    RcPacking::Pack11x16(TestTicks(), &frame[1]);
    frame[23] = 0x08U; // failsafe flag
    frame[24] = 0x00U;

    SbusParser p;
    RcFrame out{};
    // Leading garbage + corrupt-end frame + valid frame must still resync and decode
    const std::uint8_t garbage[] = {0x55U, 0x0FU, 0x01U, 0x02U};
    for (auto b : garbage) { if (p.Feed(b, 1U, out)) { return false; } }
    bool got = false;
    for (std::size_t i = 0U; i < frame.size(); ++i) { got = p.Feed(frame[i], 42U, out) || got; }
    // After garbage, the 0x0F + 3 bytes + frame may need one extra frame to flush: send frame twice
    for (std::size_t i = 0U; i < frame.size(); ++i) { got = p.Feed(frame[i], 42U, out) || got; }
    return got && out.failsafe && !out.frame_lost && out.timestamp_ms == 42U && ChannelsMatch(out);
}
static_assert(VerifySbus(), "SBUS parser round-trip failed");

consteval bool VerifyCrsf()
{
    // Link statistics frame (type 0x14, 10-byte payload): ant1 RSSI = -67 dBm, LQ = 97
    std::array<std::uint8_t, 14> stats{};
    stats[0] = 0xC8U; stats[1] = 12U; stats[2] = 0x14U;
    stats[3] = 67U; stats[4] = 70U; stats[5] = 97U;
    stats[13] = CrsfParser::Crc8(&stats[2], 11U);

    // RC channels frame (type 0x16, 22-byte payload)
    std::array<std::uint8_t, 26> rc{};
    rc[0] = 0xC8U; rc[1] = 24U; rc[2] = 0x16U;
    RcPacking::Pack11x16(TestTicks(), &rc[3]);
    rc[25] = CrsfParser::Crc8(&rc[2], 23U);

    CrsfParser p;
    RcFrame out{};
    bool got = false;
    // Garbage, then stats, then a corrupted RC frame (bad CRC), then a good RC frame
    const std::uint8_t garbage[] = {0x00U, 0x12U, 0xC8U, 0x01U};
    for (auto b : garbage) { got = p.Feed(b, 1U, out) || got; }
    for (auto b : stats) { got = p.Feed(b, 2U, out) || got; }
    if (got) { return false; } // stats frame must not produce an RC frame

    auto bad = rc;
    bad[10] ^= 0x40U;
    for (auto b : bad) { got = p.Feed(b, 3U, out) || got; }
    if (got) { return false; } // CRC failure must be rejected

    for (auto b : rc) { got = p.Feed(b, 99U, out) || got; }
    return got && out.has_link_stats && out.link_quality == 97U && out.rssi_dbm == -67
           && out.timestamp_ms == 99U && ChannelsMatch(out);
}
static_assert(VerifyCrsf(), "CRSF parser round-trip failed");

static_assert(RcPacking::TicksToUs(992) == 1500 && RcPacking::TicksToUs(172) == 988 && RcPacking::TicksToUs(1811) == 2011);
static_assert(CrsfParser{}.RequiredSerial().baud == 420000U && !CrsfParser{}.RequiredSerial().inverted);
static_assert(SbusParser{}.RequiredSerial().baud == 100000U && SbusParser{}.RequiredSerial().inverted
              && SbusParser{}.RequiredSerial().even_parity && SbusParser{}.RequiredSerial().two_stop_bits);
} // namespace

bool RcManager::Init() noexcept
{
    present_ = false;
    if (source_ == nullptr || parser_ == nullptr)
    {
        return false;
    }

    Logger& log = Logger::Instance();
    const SerialConfig cfg = parser_->RequiredSerial();

    if (!source_->SupportsPolarity(cfg.inverted))
    {
        log.Error(0U, cfg.inverted ? "rc: parser needs INVERTED pad, board pad is normal-polarity"
                                   : "rc: parser needs NORMAL pad, board pad has hardware inverter (SBUS pad)");
        return false;
    }
    if (!source_->Init(cfg))
    {
        log.Error(0U, "rc: UART init failed");
        return false;
    }

    present_ = true;
    log.Info(0U, std::string_view(parser_->Name()).starts_with("CRSF")
                     ? "rc: ready (CRSF 420000 8N1)"
                     : "rc: ready (SBUS 100000 8E2 inverted)");
    return true;
}

void RcManager::Update(std::uint32_t now_ms) noexcept
{
    if (!present_)
    {
        return;
    }

    std::array<std::uint8_t, 64> tmp{};
    for (int pass = 0; pass < 8; ++pass)
    {
        const std::size_t n = source_->Read(tmp);
        for (std::size_t i = 0U; i < n; ++i)
        {
            RcFrame frame{};
            if (parser_->Feed(tmp[i], now_ms, frame))
            {
                ++frame_count_;
                latest_.Write(frame);
            }
        }
        if (n < tmp.size())
        {
            break;
        }
    }
}

bool RcManager::LinkOk(std::uint32_t now_ms) const noexcept
{
    RcFrame f{};
    if (!present_ || !latest_.Read(f))
    {
        return false;
    }
    return !f.failsafe && (now_ms - f.timestamp_ms) <= kLinkTimeoutMs;
}

bool RcManager::GetCommand(RcCommand& out) const noexcept
{
    out = RcCommand{};

    RcFrame f{};
    if (!present_ || !latest_.Read(f) || f.failsafe)
    {
        return false;
    }

    auto read_ch = [&](std::uint8_t idx) -> std::uint16_t {
        return static_cast<std::uint16_t>(f.channels_us[idx % kRcChannelCount]);
    };

    const float half_span = std::max(1.0f, static_cast<float>(map_.max_us - map_.min_us) * 0.5f);
    const float full_span = std::max(1.0f, static_cast<float>(map_.max_us - map_.min_us));

    auto norm_axis = [&](std::uint8_t idx) -> float {
        const std::int32_t diff = static_cast<std::int32_t>(read_ch(idx)) - static_cast<std::int32_t>(map_.center_us);
        const std::int32_t db   = static_cast<std::int32_t>(map_.deadband_us);
        if (diff > -db && diff < db)
        {
            return 0.0f;
        }
        const float adj = static_cast<float>(diff > 0 ? (diff - db) : (diff + db));
        const float denom = std::max(1.0f, half_span - static_cast<float>(db));
        return std::clamp(adj / denom, -1.0f, 1.0f);
    };

    const float thr_raw = static_cast<float>(static_cast<std::int32_t>(read_ch(map_.throttle))
                                             - static_cast<std::int32_t>(map_.min_us));
    out.roll       = norm_axis(map_.roll);
    out.pitch      = norm_axis(map_.pitch);
    out.yaw        = norm_axis(map_.yaw);
    out.throttle   = std::clamp(thr_raw / full_span, 0.0f, 1.0f);
    out.arm_switch = (read_ch(map_.arm_aux) >= map_.arm_threshold_us);
    out.valid      = true;
    return true;
}

} // namespace Drone
