/**
 * @file        gpu/xenos/failed_creations.h
 * @brief       Host objects that could not be created, and when to try again.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */
#pragma once

#include <cstddef>
#include <unordered_map>

#include <rex/types.h>

namespace rex::gpu {

enum class CreationFailure : u8 {
  /** The host lacks memory (or allocations) for now. */
  kOutOfMemory,
  /** Anything else, such as a format the host does not support. It would fail the same way again.
   */
  kOther,
};

/**
 * Remembers failed creations by key. One for lack of memory may be tried again after kPauseMs, or
 * at once when host memory was freed since. Any other one is not tried again.
 *
 * Used from one thread.
 */
template <typename Key, typename Hasher>
class FailedCreations {
 public:
  static constexpr u64 kPauseMs = 1000;
  /** Bounds the memory. Past it everything is forgotten, which costs one more try for each key. */
  static constexpr size_t kMaxCount = 4096;

  /**
   * @param now_ms The current time.
   * @param freed_count Grows whenever host memory is freed.
   */
  bool MayTry(const Key& key, u64 now_ms, u64 freed_count) const {
    const auto it = failures_.find(key);
    if (it == failures_.end()) {
      return true;
    }
    const Entry& entry = it->second;
    return entry.failure == CreationFailure::kOutOfMemory &&
           (entry.freed_count != freed_count || now_ms - entry.time_ms >= kPauseMs);
  }

  void Failed(const Key& key, CreationFailure failure, u64 now_ms, u64 freed_count) {
    if (failures_.size() >= kMaxCount && !failures_.contains(key)) {
      failures_.clear();
    }
    failures_.insert_or_assign(key, Entry{now_ms, freed_count, failure});
  }

  void Created(const Key& key) {
    if (!failures_.empty()) {
      failures_.erase(key);
    }
  }

  /** Forgets those for lack of memory, called after a cache was cleared. */
  void ForgetOutOfMemory() {
    std::erase_if(failures_, [](const auto& failure) {
      return failure.second.failure == CreationFailure::kOutOfMemory;
    });
  }

  void Clear() { failures_.clear(); }

  size_t GetCount() const { return failures_.size(); }

 private:
  struct Entry {
    u64 time_ms;
    u64 freed_count;
    CreationFailure failure;
  };

  std::unordered_map<Key, Entry, Hasher> failures_;
};

}  // namespace rex::gpu
