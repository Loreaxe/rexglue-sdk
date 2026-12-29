/**
 * @file        gpu/xenos/resolve_reads.h
 * @brief       The resolves the title's CPU is about to read.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <mutex>
#include <optional>

#include <rex/gpu/resolve_read.h>
#include <rex/types.h>

namespace rex::gpu {

/**
 * Keeps the addresses that guest threads stated until the resolve that writes each one takes it.
 *
 * It holds kCapacity addresses. One more replaces the oldest, so an address whose resolve never
 * comes is forgotten in the end.
 */
class ResolveReads {
 public:
  static constexpr size_t kCapacity = 16;

  /**
   * States that the CPU reads the next resolve covering an address. Any thread.
   *
   * An address stated again before its resolve keeps its place, and kThisResolve wins.
   *
   * @param physical_address An address in the resolved range.
   * @param read How new the data must be.
   */
  void Expect(u32 physical_address, ResolveRead read) {
    physical_address &= kPhysicalAddressMask;
    std::lock_guard lock(mutex_);
    for (Entry& entry : entries_) {
      if (entry.expected && entry.address == physical_address) {
        if (read == ResolveRead::kThisResolve && entry.read != read) {
          entry.read = read;
          this_resolve_count_.fetch_add(1, std::memory_order_release);
        }
        return;
      }
    }
    Entry* place = nullptr;
    for (Entry& entry : entries_) {
      if (!entry.expected) {
        place = &entry;
        break;
      }
      if (place == nullptr || entry.order < place->order) {
        place = &entry;
      }
    }
    if (!place->expected) {
      count_.fetch_add(1, std::memory_order_release);
    } else if (place->read == ResolveRead::kThisResolve) {
      this_resolve_count_.fetch_sub(1, std::memory_order_release);
    }
    if (read == ResolveRead::kThisResolve) {
      this_resolve_count_.fetch_add(1, std::memory_order_release);
    }
    *place = Entry{true, physical_address, read, ++last_order_};
  }

  /** Tells whether any address is stated, without the lock. */
  bool HasAny() const { return count_.load(std::memory_order_acquire) != 0; }

  /**
   * Tells whether the data of a resolve to come is stated, without the lock. The draws until that
   * resolve make its picture.
   */
  bool ExpectsThisResolve() const {
    return this_resolve_count_.load(std::memory_order_acquire) != 0;
  }

  /**
   * Takes every address in a resolved range. Command processor thread.
   *
   * @param address Physical address of the range.
   * @param length Its length in bytes.
   * @return The newest data any of them needs, or nothing when none is in the range.
   */
  std::optional<ResolveRead> Take(u32 address, u32 length) {
    if (!HasAny()) {
      return std::nullopt;
    }
    address &= kPhysicalAddressMask;
    std::optional<ResolveRead> taken;
    std::lock_guard lock(mutex_);
    for (Entry& entry : entries_) {
      if (!entry.expected || entry.address < address || entry.address - address >= length) {
        continue;
      }
      if (!taken || entry.read == ResolveRead::kThisResolve) {
        taken = entry.read;
      }
      if (entry.read == ResolveRead::kThisResolve) {
        this_resolve_count_.fetch_sub(1, std::memory_order_release);
      }
      entry.expected = false;
      count_.fetch_sub(1, std::memory_order_release);
    }
    return taken;
  }

 private:
  static constexpr u32 kPhysicalAddressMask = 0x1FFFFFFF;

  struct Entry {
    bool expected = false;
    u32 address = 0;
    ResolveRead read = ResolveRead::kThisResolve;
    u64 order = 0;
  };

  std::mutex mutex_;
  std::array<Entry, kCapacity> entries_{};
  u64 last_order_ = 0;
  std::atomic<u32> count_{0};
  std::atomic<u32> this_resolve_count_{0};
};

}  // namespace rex::gpu
