#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <vector>

#include "Interfaces/IBarometer.h"
#include "Interfaces/IRxByteSource.h"

namespace Fakes
{

class FakeBarometer final : public Drone::IBarometer
{
public:
    bool Init() noexcept override { return init_ok; }
    bool Read(Drone::BaroRaw& out) noexcept override
    {
        if (fail_reads > 0) { --fail_reads; healthy = false; return false; }
        out = next;
        healthy = true;
        return true;
    }
    bool IsHealthy() const noexcept override { return healthy; }

    bool init_ok = true;
    int  fail_reads = 0;
    bool healthy = true;
    Drone::BaroRaw next{101325.0f, 20.0f};
};

class FakeRxByteSource final : public Drone::IRxByteSource
{
public:
    explicit FakeRxByteSource(bool inverted_pad) : inverted_pad_(inverted_pad) {}

    bool SupportsPolarity(bool inverted) const noexcept override { return inverted == inverted_pad_; }
    bool Init(const Drone::SerialConfig& cfg) noexcept override { applied = cfg; ++init_calls; return init_ok; }

    std::size_t Read(std::span<std::uint8_t> dst) noexcept override
    {
        std::size_t n = 0;
        while (n < dst.size() && !fifo.empty()) { dst[n++] = fifo.front(); fifo.pop_front(); }
        return n;
    }

    void Push(const std::vector<std::uint8_t>& bytes) { fifo.insert(fifo.end(), bytes.begin(), bytes.end()); }

    std::deque<std::uint8_t> fifo;
    Drone::SerialConfig      applied{};
    bool init_ok = true;
    int  init_calls = 0;

private:
    bool inverted_pad_;
};

} // namespace Fakes
