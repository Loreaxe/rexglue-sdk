/**
 * @file        gpu/xenos/repeated_failure.h
 * @brief       A failure that repeats with every draw, written a few times instead of every time.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */
#pragma once

#include <chrono>
#include <format>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>

#include <rex/logging/log_category.h>
#include <rex/types.h>

namespace rex::gpu {

/**
 * Counts the failures of one kind and says which of them to write. The first one with a key is
 * written at once, after it one line at most every kInterval with the count since the line before.
 * A draw that fails for want of video memory fails thousands of times a second.
 *
 * Used from one thread.
 *
 * @tparam Key Tells different causes apart, so that one does not hide the other. From a small set.
 */
template <typename Key = i32>
class RepeatedFailure {
 public:
  using Clock = std::chrono::steady_clock;
  static constexpr Clock::duration kInterval = std::chrono::seconds(5);

  struct Line {
    /** Failures since the line before, with this one. */
    u64 count;
    /** Since the line before, 0 for the first one. */
    std::chrono::seconds period;
  };

  struct Recovery {
    u64 count;
    /** From the first failure to the last one. */
    std::chrono::seconds period;
  };

  /** Counts a failure. Returns the line to write, or std::nullopt when it is only counted. */
  std::optional<Line> Count(const Key& key, Clock::time_point now) {
    if (!count_) {
      first_ = now;
    }
    ++count_;
    last_ = now;
    auto [it, is_new] = series_.try_emplace(key);
    Series& series = it->second;
    ++series.unwritten;
    if (!is_new && now - series.written < kInterval) {
      return std::nullopt;
    }
    const Line line{series.unwritten,
                    is_new ? std::chrono::seconds(0) : Seconds(now - series.written)};
    series = {now, 0};
    return line;
  }

  /** Counts a failure and writes it as an error when it is due, else formats nothing. */
  template <typename... Args>
  void Write(const Key& key, std::format_string<const Args&...> format, const Args&... args) {
    if (const std::optional<Line> line = Count(key, Clock::now())) {
      const std::string text = std::format(format, args...);
      if (line->count == 1) {
        REXGPU_ERROR("{}", text);
      } else {
        REXGPU_ERROR("{} ({} times in the last {} s)", text, line->count, line->period.count());
      }
    }
  }

  /** Whether a failure was counted that TakeRecovery has not returned. */
  bool IsFailing() const { return count_ != 0; }

  /**
   * Called when the same work succeeds. Returns the failures there were once none came for
   * kInterval, and starts anew: a success between two failures is not the end of them.
   */
  std::optional<Recovery> TakeRecovery(Clock::time_point now) {
    if (!count_ || now - last_ < kInterval) {
      return std::nullopt;
    }
    const Recovery recovery{count_, Seconds(last_ - first_)};
    count_ = 0;
    series_.clear();
    return recovery;
  }

 private:
  struct Series {
    Clock::time_point written{};
    u64 unwritten = 0;
  };

  static std::chrono::seconds Seconds(Clock::duration duration) {
    return std::chrono::round<std::chrono::seconds>(duration);
  }

  std::map<Key, Series> series_;
  u64 count_ = 0;
  Clock::time_point first_{};
  Clock::time_point last_{};
};

}  // namespace rex::gpu
