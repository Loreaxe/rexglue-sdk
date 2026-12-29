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
 * The command processor runs behind the guest. A read stated with the address of the title's next
 * command counts only once the command processor is there, so an older draw or resolve never takes
 * it for its own.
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
   * An address stated again before the read counts keeps its place, and kThisResolve wins.
   *
   * @param physical_address An address in the resolved range.
   * @param read How new the data must be.
   * @param command_address Address of the first command after the statement. The read counts at
   *                        once when it is 0.
   */
  void Expect(u32 physical_address, ResolveRead read, u32 command_address = 0) {
    physical_address &= kPhysicalAddressMask;
    command_address &= kPhysicalAddressMask;
    const State state = command_address != 0 ? State::kStated : State::kReached;
    std::lock_guard lock(mutex_);
    Entry* place = nullptr;
    for (Entry& entry : entries_) {
      if (entry.state == state && entry.address == physical_address) {
        read = read == ResolveRead::kThisResolve ? read : entry.read;
        const u64 order = entry.order;
        // The first command stays: the draws of the first statement are older.
        const u32 first_command = entry.command_address;
        Set(entry, Entry{state, physical_address, first_command, read, order});
        return;
      }
    }
    for (Entry& entry : entries_) {
      if (entry.state == State::kFree) {
        place = &entry;
        break;
      }
      if (place == nullptr || entry.order < place->order) {
        place = &entry;
      }
    }
    Set(*place, Entry{state, physical_address, command_address, read, ++last_order_});
  }

  /**
   * Counts the reads whose command the command processor has reached. Command processor thread,
   * between two packets of a command buffer.
   *
   * @param begin Physical address the command buffer starts at.
   * @param end Physical address of the next packet, or the end of the buffer after its last one.
   */
  void Reach(u32 begin, u32 end) {
    if (stated_count_.load(std::memory_order_acquire) == 0) {
      return;
    }
    begin &= kPhysicalAddressMask;
    end &= kPhysicalAddressMask;
    std::lock_guard lock(mutex_);
    for (Entry& entry : entries_) {
      if (entry.state == State::kStated && entry.command_address >= begin &&
          entry.command_address <= end) {
        Entry reached = entry;
        reached.state = State::kReached;
        Set(entry, reached);
      }
    }
  }

  /** Tells whether any read counts, without the lock. */
  bool HasAny() const { return count_.load(std::memory_order_acquire) != 0; }

  /**
   * Tells whether a read of the resolve's own data counts, without the lock. The draws until that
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
      if (entry.state != State::kReached || entry.address < address ||
          entry.address - address >= length) {
        continue;
      }
      if (!taken || entry.read == ResolveRead::kThisResolve) {
        taken = entry.read;
      }
      Set(entry, Entry{});
    }
    return taken;
  }

 private:
  static constexpr u32 kPhysicalAddressMask = 0x1FFFFFFF;

  enum class State : u8 {
    kFree,
    /** Stated, with older commands still to be executed. */
    kStated,
    /** Counts for the next draws and resolves. */
    kReached,
  };

  struct Entry {
    State state = State::kFree;
    u32 address = 0;
    u32 command_address = 0;
    ResolveRead read = ResolveRead::kThisResolve;
    u64 order = 0;

    bool IsThisResolve() const {
      return state == State::kReached && read == ResolveRead::kThisResolve;
    }
  };

  /** Replaces an entry and keeps the counts right. Under the lock. */
  void Set(Entry& entry, const Entry& value) {
    const auto count = [](std::atomic<u32>& counter, bool before, bool after) {
      if (before != after) {
        counter.fetch_add(after ? 1 : ~UINT32_C(0), std::memory_order_acq_rel);
      }
    };
    count(stated_count_, entry.state == State::kStated, value.state == State::kStated);
    count(count_, entry.state == State::kReached, value.state == State::kReached);
    count(this_resolve_count_, entry.IsThisResolve(), value.IsThisResolve());
    entry = value;
  }

  std::mutex mutex_;
  std::array<Entry, kCapacity> entries_{};
  u64 last_order_ = 0;
  std::atomic<u32> stated_count_{0};
  std::atomic<u32> count_{0};
  std::atomic<u32> this_resolve_count_{0};
};

}  // namespace rex::gpu
