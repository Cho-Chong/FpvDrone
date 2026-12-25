#pragma once

#include <atomic>
#include <cstdint>
#include <type_traits>

namespace Drone
{

/**
 * Single-writer / multi-reader sequence lock for publishing a trivially-copyable snapshot
 * (e.g., latest sensor sample) from one context to others without blocking either side.
 *
 * - Writer (ISR or task) never waits: seq goes odd while writing, even when stable.
 * - Reader retries if it overlapped a write; returns false after kMaxRetries (never spins forever).
 * - Safe to call Write() from the 8 kHz bare-metal ISR and Read() from FreeRTOS tasks (and vice versa).
 */
template <typename T>
class SeqLock
{
    static_assert(std::is_trivially_copyable_v<T>, "SeqLock<T> requires a trivially copyable T");

public:
    static constexpr int kMaxRetries = 4;

    void Write(const T& value) noexcept
    {
        const std::uint32_t s = seq_.load(std::memory_order_relaxed);
        seq_.store(s + 1U, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        data_ = value;
        std::atomic_thread_fence(std::memory_order_release);
        seq_.store(s + 2U, std::memory_order_release);
    }

    // Returns false if nothing has ever been written or a consistent copy could not be obtained
    bool Read(T& out) const noexcept
    {
        for (int i = 0; i < kMaxRetries; ++i)
        {
            const std::uint32_t s1 = seq_.load(std::memory_order_acquire);
            if (s1 == 0U)
            {
                return false;
            }
            if ((s1 & 1U) != 0U)
            {
                continue;
            }
            out = data_;
            std::atomic_thread_fence(std::memory_order_acquire);
            if (seq_.load(std::memory_order_relaxed) == s1)
            {
                return true;
            }
        }
        return false;
    }

private:
    std::atomic<std::uint32_t> seq_{0U};
    T                          data_{};
};

} // namespace Drone
