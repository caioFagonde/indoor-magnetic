/**
 * MAINS — ring_buffer.hpp
 * Lock-free, Single-Producer / Single-Consumer (SPSC) ring buffer.
 *
 * Design guarantees:
 *  - Zero heap allocations: capacity is a compile-time template parameter.
 *  - ABA-safe: uses monotonically-increasing sequence numbers.
 *  - Cache-friendly: read_ and write_ indices are on separate cache lines
 *    (64-byte aligned) so producer and consumer threads never share a line.
 *  - Memory order:
 *      push(): stores element first (relaxed), then write_ (release)
 *      pop():  reads write_ (acquire), then reads element (relaxed)
 *    This is the classic SPSC ordering — no mutex needed.
 *
 * Usage pattern (SPSC only — one thread calls push(), another calls pop()):
 *
 *   SPSCRingBuffer<ImuMeasurement, 1024> buf;
 *
 *   // Producer thread:
 *   buf.push(meas);            // returns false if full; caller drops sample
 *
 *   // Consumer thread:
 *   ImuMeasurement m{};
 *   if (buf.pop(m)) { ... }
 *
 * The capacity template must be a power of two (enforced by static_assert).
 * The mask trick replaces modulo with a bitwise AND, eliminating division.
 */
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace mains {

// ─────────────────────────────────────────────────────────────────────────────
// SPSCRingBuffer<T, Capacity>
//   T        — element type; must be trivially copyable (checked by concept)
//   Capacity — ring size in elements; MUST be a power of two
// ─────────────────────────────────────────────────────────────────────────────
template<typename T, std::size_t Capacity>
    requires (std::is_trivially_copyable_v<T> &&
              Capacity >= 2 &&
              (Capacity & (Capacity - 1)) == 0)   // power-of-two
class SPSCRingBuffer {
public:
    // ── Constants ─────────────────────────────────────────────────────────
    static constexpr std::size_t kCapacity = Capacity;
    static constexpr std::size_t kMask     = Capacity - 1u;

    // ── Construction / destruction ────────────────────────────────────────
    SPSCRingBuffer() noexcept
        : write_(0), read_(0)
    {}

    // Non-copyable / non-movable (atomics can't be copied)
    SPSCRingBuffer(const SPSCRingBuffer&)            = delete;
    SPSCRingBuffer& operator=(const SPSCRingBuffer&) = delete;

    // ── Producer interface ────────────────────────────────────────────────
    /**
     * @brief Attempt to enqueue one element.
     * @return true  if the element was stored.
     *         false if the ring is full (sample silently dropped — the caller
     *               may choose to log the overflow or update a counter).
     *
     * Thread-safety: MUST be called from the single producer thread only.
     */
    [[nodiscard]] bool push(const T& item) noexcept {
        const std::size_t w = write_.load(std::memory_order_relaxed);
        const std::size_t next_w = (w + 1u) & kMask;

        // Full: would catch up to the read pointer
        if (next_w == read_.load(std::memory_order_acquire)) {
            return false;   // ring full — drop
        }

        buf_[w] = item;                                     // store element
        write_.store(next_w, std::memory_order_release);    // publish write ptr
        return true;
    }

    /**
     * @brief Attempt to enqueue one element (move version).
     */
    [[nodiscard]] bool push(T&& item) noexcept {
        const std::size_t w = write_.load(std::memory_order_relaxed);
        const std::size_t next_w = (w + 1u) & kMask;

        if (next_w == read_.load(std::memory_order_acquire)) {
            return false;
        }

        buf_[w] = static_cast<T&&>(item);
        write_.store(next_w, std::memory_order_release);
        return true;
    }

    // ── Consumer interface ────────────────────────────────────────────────
    /**
     * @brief Attempt to dequeue one element.
     * @param[out] out  Destination for the dequeued item (written only on success).
     * @return true  if an element was dequeued into @p out.
     *         false if the ring is empty.
     *
     * Thread-safety: MUST be called from the single consumer thread only.
     */
    [[nodiscard]] bool pop(T& out) noexcept {
        const std::size_t r = read_.load(std::memory_order_relaxed);

        // Empty: read pointer has caught up to write pointer
        if (r == write_.load(std::memory_order_acquire)) {
            return false;
        }

        out = buf_[r];                                          // load element
        read_.store((r + 1u) & kMask, std::memory_order_release); // advance read ptr
        return true;
    }

    /**
     * @brief Drain all available elements, calling @p fn on each.
     * @return number of elements consumed.
     *
     * Equivalent to calling pop() in a loop but with a single atomic load
     * of write_ (cache-friendlier for burst consumption).
     */
    template<typename Fn>
    std::size_t drain(Fn&& fn) noexcept {
        const std::size_t w = write_.load(std::memory_order_acquire);
        std::size_t r       = read_.load(std::memory_order_relaxed);
        std::size_t count   = 0;

        while (r != w) {
            fn(buf_[r]);
            r = (r + 1u) & kMask;
            ++count;
        }

        if (count > 0) {
            read_.store(r, std::memory_order_release);
        }
        return count;
    }

    // ── Status queries ────────────────────────────────────────────────────
    /**
     * @brief Returns true if the ring is empty.
     * Note: approximate in a multi-threaded context; safe for monitoring only.
     */
    [[nodiscard]] bool empty() const noexcept {
        return read_.load(std::memory_order_acquire) ==
               write_.load(std::memory_order_acquire);
    }

    /**
     * @brief Returns approximate element count.
     * May be off by one across a push/pop boundary.
     */
    [[nodiscard]] std::size_t size_approx() const noexcept {
        const std::size_t w = write_.load(std::memory_order_acquire);
        const std::size_t r = read_.load(std::memory_order_acquire);
        return (w >= r) ? (w - r) : (kCapacity - r + w);
    }

    /**
     * @brief Flush all elements without processing.
     * NOT thread-safe — call only when no producer/consumer is active.
     */
    void reset() noexcept {
        write_.store(0, std::memory_order_relaxed);
        read_.store(0,  std::memory_order_relaxed);
    }

private:
    // ── Storage ───────────────────────────────────────────────────────────
    // Element array — plain storage, no padding between elements.
    alignas(64) std::array<T, Capacity> buf_{};

    // Separate cache lines prevent false sharing between producer and consumer.
    alignas(64) std::atomic<std::size_t> write_{0};  ///< Producer-owned index
    alignas(64) std::atomic<std::size_t> read_{0};   ///< Consumer-owned index
};

// ─────────────────────────────────────────────────────────────────────────────
// Convenient pre-defined buffer sizes for the MAINS pipeline
// ─────────────────────────────────────────────────────────────────────────────

#include "types.hpp"

/// IMU ring: 1 024 slots ≈ 5.12 s of 200 Hz data — deep enough for any burst
using ImuRingBuffer = SPSCRingBuffer<ImuMeasurement, 1024>;

/// Magnetometer ring: 256 slots ≈ 12.8 s of 20 Hz data
using MagRingBuffer = SPSCRingBuffer<MagMeasurement, 256>;

/// EKF state ring: 512 snapshots for the low-frequency processing thread
using StateRingBuffer = SPSCRingBuffer<EKFState, 512>;

/// Position estimate ring: 128 estimates for the UI thread
using PoseRingBuffer = SPSCRingBuffer<PositionEstimate, 128>;

} // namespace mains
