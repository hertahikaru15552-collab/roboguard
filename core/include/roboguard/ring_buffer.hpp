#pragma once
#include <array>
#include <atomic>
#include <cstdint>

namespace roboguard {
// Single producer and single consumer. Full queue preserves unread frames.
template<class T, std::size_t Capacity>
class RingBuffer {
    static_assert(Capacity > 0 && (Capacity & (Capacity-1)) == 0);
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
public:
    bool push(const T& frame) noexcept {
        const auto w = write_.load(std::memory_order_relaxed);
        if (w - read_.load(std::memory_order_acquire) == Capacity) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        frames_[w % Capacity] = frame;
        write_.store(w + 1, std::memory_order_release);
        return true;
    }
    bool pop(T& frame) noexcept {
        const auto r = read_.load(std::memory_order_relaxed);
        if (r == write_.load(std::memory_order_acquire)) return false;
        frame = frames_[r % Capacity];
        read_.store(r + 1, std::memory_order_release);
        return true;
    }
    std::uint64_t dropped() const noexcept { return dropped_.load(std::memory_order_relaxed); }
private:
    std::array<T, Capacity> frames_{};
    alignas(64) std::atomic<std::uint64_t> write_{}, dropped_{};
    alignas(64) std::atomic<std::uint64_t> read_{};
};
}  // namespace roboguard
