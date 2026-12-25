#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace Drone
{

/**
 * Fixed-capacity, zero-heap, lock-free MPSC (Multi-Producer, Single-Consumer) ring buffer
 * based on Dmitry Vyukov's bounded sequence-numbered queue.
 *
 * Designed for STM32F4 / Cortex-M4F (uses native LDREX/STREX atomics, zero IRQ masking):
 * - Multiple concurrent producers (e.g. 8 kHz bare-metal ISR + FreeRTOS tasks) can safely
 *   claim and fill slots in-place without disabling interrupts or deadlocking on preemption.
 * - Single consumer (e.g. LogTask) reads slots in-place via PeekRead() / ReleaseRead() with
 *   zero copies.
 * - Power-of-2 Capacity enables bitmask indexing and clean 32-bit wrap-around arithmetic.
 */
template <typename T, std::size_t Capacity>
class RingBuffer
{
    static_assert(Capacity >= 2U, "Capacity must be at least 2");
    static_assert((Capacity & (Capacity - 1U)) == 0U, "Capacity must be a power of 2");
    static_assert(Capacity <= 0x40000000U, "Capacity must fit signed 32-bit sequence diff");
    static_assert(std::is_trivially_copyable_v<T>, "T must be trivially copyable for safe ISR/embedded buffering");
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free, "uint32_t atomics must be lock-free");

public:
    struct WriteHandle
    {
        T* data = nullptr;
        std::uint32_t pos = 0U;

        explicit operator bool() const noexcept { return data != nullptr; }
    };

    RingBuffer() noexcept
    {
        for (std::uint32_t i = 0U; i < static_cast<std::uint32_t>(Capacity); ++i)
        {
            storage_[i].seq.store(i, std::memory_order_relaxed);
        }
    }

    // Non-copyable / non-movable (owns static backing storage)
    RingBuffer(const RingBuffer&) = delete;
    RingBuffer& operator=(const RingBuffer&) = delete;

    // --- Zero-Copy Producer API (safe from multiple tasks & high-priority ISRs) ---

    // Reserves an exclusive slot to write in-place. Returns empty handle (bool == false) if full.
    WriteHandle ClaimWrite() noexcept
    {
        std::uint32_t pos = enqueue_pos_.load(std::memory_order_relaxed);
        for (;;)
        {
            Slot& slot = storage_[pos & kMask];
            const std::uint32_t seq = slot.seq.load(std::memory_order_acquire);
            const std::int32_t diff = static_cast<std::int32_t>(seq - pos);

            if (diff == 0)
            {
                if (enqueue_pos_.compare_exchange_weak(
                        pos, pos + 1U,
                        std::memory_order_relaxed,
                        std::memory_order_relaxed))
                {
                    return WriteHandle{&slot.data, pos};
                }
            }
            else if (diff < 0)
            {
                dropped_.fetch_add(1U, std::memory_order_relaxed);
                return WriteHandle{};
            }
            else
            {
                pos = enqueue_pos_.load(std::memory_order_relaxed);
            }
        }
    }

    // Publishes a previously claimed slot to the consumer.
    void CommitWrite(const WriteHandle& handle) noexcept
    {
        if (handle.data != nullptr)
        {
            storage_[handle.pos & kMask].seq.store(handle.pos + 1U, std::memory_order_release);
        }
    }

    // Convenience copy-push built on top of ClaimWrite / CommitWrite.
    bool Push(const T& item) noexcept
    {
        const WriteHandle slot = ClaimWrite();
        if (!slot)
        {
            return false;
        }
        *slot.data = item;
        CommitWrite(slot);
        return true;
    }

    // --- Zero-Copy Single-Consumer API (LogTask only) ---

    // Returns pointer to next committed item in-place, or nullptr if empty / still being written.
    const T* PeekRead() const noexcept
    {
        const std::uint32_t pos = dequeue_pos_.load(std::memory_order_relaxed);
        const Slot& slot = storage_[pos & kMask];
        const std::uint32_t seq = slot.seq.load(std::memory_order_acquire);
        const std::int32_t diff = static_cast<std::int32_t>(seq - (pos + 1U));

        if (diff != 0)
        {
            return nullptr;
        }
        return &slot.data;
    }

    // Releases the slot returned by PeekRead() back to producers for the next lap.
    // Must only be called after PeekRead() returned non-null.
    void ReleaseRead() noexcept
    {
        const std::uint32_t pos = dequeue_pos_.load(std::memory_order_relaxed);
        storage_[pos & kMask].seq.store(
            pos + static_cast<std::uint32_t>(Capacity),
            std::memory_order_release);
        dequeue_pos_.store(pos + 1U, std::memory_order_relaxed);
    }

    // Convenience copy-pop built on top of PeekRead / ReleaseRead.
    bool Pop(T& out) noexcept
    {
        const T* item = PeekRead();
        if (item == nullptr)
        {
            return false;
        }
        out = *item;
        ReleaseRead();
        return true;
    }

    // --- Diagnostics ---

    std::size_t Size() const noexcept
    {
        const std::uint32_t head = enqueue_pos_.load(std::memory_order_relaxed);
        const std::uint32_t tail = dequeue_pos_.load(std::memory_order_relaxed);
        return static_cast<std::size_t>(head - tail);
    }

    bool Empty() const noexcept { return PeekRead() == nullptr; }
    bool Full() const noexcept { return Size() >= Capacity; }
    static constexpr std::size_t MaxCapacity() noexcept { return Capacity; }

    std::uint32_t DroppedCount() const noexcept
    {
        return dropped_.load(std::memory_order_relaxed);
    }

    // Call only when all producers and consumer are stopped/quiesced.
    void Reset() noexcept
    {
        enqueue_pos_.store(0U, std::memory_order_relaxed);
        dequeue_pos_.store(0U, std::memory_order_relaxed);
        dropped_.store(0U, std::memory_order_relaxed);
        for (std::uint32_t i = 0U; i < static_cast<std::uint32_t>(Capacity); ++i)
        {
            storage_[i].seq.store(i, std::memory_order_relaxed);
        }
    }

private:
    struct Slot
    {
        std::atomic<std::uint32_t> seq{0U};
        T data{};
    };

    static constexpr std::uint32_t kMask = static_cast<std::uint32_t>(Capacity - 1U);

    std::array<Slot, Capacity> storage_{};
    std::atomic<std::uint32_t> enqueue_pos_{0U};
    std::atomic<std::uint32_t> dequeue_pos_{0U};
    std::atomic<std::uint32_t> dropped_{0U};
};

} // namespace Drone
