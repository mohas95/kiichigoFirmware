#pragma once
/// @file
/// @brief SpscQueue: a lock-free single-producer / single-consumer ring buffer.

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace kiichigo {

/// Fixed-size, lock-free, single-producer / single-consumer ring buffer.
///
/// Safe for exactly one producer context and one consumer context (e.g. core 0 → core 1, or
/// main loop → interrupt). Uses only atomic loads and stores, so it is lock-free on the
/// Cortex-M0+ (RP2040) as well as the Cortex-M33 (RP2350). No heap allocation.
///
/// @tparam T element type (copied in and out)
/// @tparam N capacity, a power of two
template <typename T, size_t N>
class SpscQueue {
    static_assert(N >= 2 && (N & (N - 1)) == 0, "capacity must be a power of two");

public:
    /// Maximum number of queued items.
    static constexpr size_t capacity() { return N; }

    /// Producer side: appends a copy of `item`.
    /// @return false if the queue is full.
    bool push(const T& item) {
        const uint32_t head = head_.load(std::memory_order_relaxed);
        const uint32_t tail = tail_.load(std::memory_order_acquire);
        if (head - tail >= N) return false;
        buf_[head & (N - 1)] = item;
        head_.store(head + 1, std::memory_order_release);
        return true;
    }

    /// Consumer side: removes the oldest item into `out`.
    /// @return false if the queue is empty.
    bool pop(T& out) {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (head == tail) return false;
        out = buf_[tail & (N - 1)];
        tail_.store(tail + 1, std::memory_order_release);
        return true;
    }

    /// Consumer side: the oldest item without removing it, or nullptr if empty.
    const T* peek() const {
        const uint32_t tail = tail_.load(std::memory_order_relaxed);
        const uint32_t head = head_.load(std::memory_order_acquire);
        if (head == tail) return nullptr;
        return &buf_[tail & (N - 1)];
    }

    /// Consumer side: discards everything currently queued.
    void clear() { tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release); }

    /// Number of queued items. Either side; approximate while the other side is active.
    size_t size() const {
        return head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire);
    }
    /// True if size() is 0.
    bool empty() const { return size() == 0; }

private:
    T buf_[N];
    std::atomic<uint32_t> head_{0};
    std::atomic<uint32_t> tail_{0};
};

}  // namespace kiichigo
