#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Drone
{

/**
 * Fixed-capacity, zero-heap, lock-free SPSC (Single-Producer, Single-Consumer) ring buffer.
 *
 * Designed for embedded STM32F4 / Cortex-M4F use (e.g. RingBuffer<drone_LogPacket, 64>).
 * - Power-of-2 Capacity enables bitmask indexing and uses all Capacity slots.
 * - Free-running atomic head/tail indices ensure safe wrap-around and acquire/release ordering.
 * - Non-blocking Push(): drops incoming item and increments DroppedCount() when full.
 *
 * Concurrency note:
 * - Safe lock-free for 1 producer (including an 8 kHz bare-metal ISR) + 1 consumer (LogTask).
 * - If multiple producers (e.g. several FreeRTOS tasks + ISR) push into the SAME instance,
 *   serialize Push() externally (or use separate SPSC buffers per producer domain).
 */
template <typename T, std::size_t Capacity>
class RingBuffer
{
    static_assert(Capacity >= 2U, "Capacity must be at least 2");
    static_assert((Capacity & (Capacity - 1U)) == 0U, "Capacity must be a power of 2");
    static_assert(std::is_trivially_copyable_v<T>, "T must be trivially copyable for safe ISR/embedded buffering");
    static_assert(std::atomic<std::size_t>::is_always_lock_free, "size_t atomics must be lock-free");

public:
    constexpr RingBuffer() = default;

    // Non-copyable / non-movable (owns static backing storage)
    RingBuffer(const RingBuffer&) = delete;
    RingBuffer& operator=(const RingBuffer&) = delete;

    // Producer API: returns false and counts drop if buffer is full (never blocks)
    bool Push(const T& item) noexcept
    {
        const std::size_t head = head_.load(std::memory_order_relaxed);
        const std::size_t tail = tail_.load(std::memory_order_acquire);

        if ((head - tail) >= Capacity)
        {
            dropped_.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }

        storage_[head & kMask] = item;
        head_.store(head + 1U, std::memory_order_release);
        return true;
    }

    // Consumer API: returns false if buffer is empty
    bool Pop(T& out) noexcept
    {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        const std::size_t head = head_.load(std::memory_order_acquire);

        if (head == tail)
        {
            return false;
        }

        out = storage_[tail & kMask];
        tail_.store(tail + 1U, std::memory_order_release);
        return true;
    }

    // Consumer-side peek without removing
    bool Peek(T& out) const noexcept
    {
        const std::size_t tail = tail_.load(std::memory_order_relaxed);
        const std::size_t head = head_.load(std::memory_order_acquire);

        if (head == tail)
        {
            return false;
        }

        out = storage_[tail & kMask];
        return true;
    }

    std::size_t Size() const noexcept
    {
        const std::size_t head = head_.load(std::memory_order_acquire);
        const std::size_t tail = tail_.load(std::memory_order_acquire);
        return head - tail;
    }

    bool Empty() const noexcept { return Size() == 0U; }
    bool Full() const noexcept { return Size() >= Capacity; }
    static constexpr std::size_t MaxCapacity() noexcept { return Capacity; }

    std::uint32_t DroppedCount() const noexcept
    {
        return dropped_.load(std::memory_order_relaxed);
    }

    // Call only when producer and consumer are stopped/quiesced
    void Reset() noexcept
    {
        head_.store(0U, std::memory_order_relaxed);
        tail_.store(0U, std::memory_order_relaxed);
        dropped_.store(0U, std::memory_order_relaxed);
    }

private:
    static constexpr std::size_t kMask = Capacity - 1U;

    std::array<T, Capacity> storage_{};
    std::atomic<std::size_t> head_{0U};
    std::atomic<std::size_t> tail_{0U};
    std::atomic<std::uint32_t> dropped_{0U};
};

} // namespace Drone
