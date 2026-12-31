/**
 * @file        tests/unit/gpu/repeated_failure_test.cpp
 * @brief       Failures that repeat with every draw: few lines, right counts, none hidden.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#include <chrono>
#include <string>
#include <vector>

#include <rex/logging/logger.h>

#include "gpu/xenos/repeated_failure.h"

namespace {

using namespace std::chrono_literals;
using rex::gpu::RepeatedFailure;
using Clock = RepeatedFailure<>::Clock;

constexpr rex::i32 kOutOfDeviceMemory = -2;
constexpr rex::i32 kTooManyObjects = -10;

/** Sums what lines say, plus how many there were. */
struct Written {
  rex::u64 lines = 0;
  rex::u64 failures = 0;

  void Add(const std::optional<RepeatedFailure<>::Line>& line) {
    if (line) {
      ++lines;
      failures += line->count;
    }
  }
};

}  // namespace

REX_TEST_CASE("Repeated failures give one line per interval with the right count", "[gpu]") {
  RepeatedFailure<> failure;
  Written written;
  const Clock::time_point start{1h};
  // 19 seconds of 10000 failures a second, as a game with a full graphics card had them.
  for (int i = 0; i < 190000; ++i) {
    written.Add(failure.Count(kOutOfDeviceMemory, start + i * 100us));
  }
  CHECK(written.lines == 4);
  CHECK(written.failures == 150001);
  // What was only counted is in the next line.
  const auto next = failure.Count(kOutOfDeviceMemory, start + 20s);
  REQUIRE(next);
  CHECK(next->count == 40000);
  CHECK(next->period == 5s);
}

REX_TEST_CASE("The first repeated failure is written at once and alone", "[gpu]") {
  RepeatedFailure<> failure;
  CHECK_FALSE(failure.IsFailing());
  const auto line = failure.Count(kOutOfDeviceMemory, Clock::time_point{});
  REQUIRE(line);
  CHECK(line->count == 1);
  CHECK(line->period == 0s);
  CHECK(failure.IsFailing());
}

REX_TEST_CASE("A different failure is not hidden by one that repeats", "[gpu]") {
  RepeatedFailure<> failure;
  const Clock::time_point start{1h};
  for (int i = 0; i < 1000; ++i) {
    (void)failure.Count(kOutOfDeviceMemory, start + i * 1ms);
  }
  const auto other = failure.Count(kTooManyObjects, start + 1s);
  REQUIRE(other);
  CHECK(other->count == 1);
  CHECK_FALSE(failure.Count(kTooManyObjects, start + 2s));
  const auto first_again = failure.Count(kOutOfDeviceMemory, start + 5s);
  REQUIRE(first_again);
  CHECK(first_again->count == 1000);
}

REX_TEST_CASE("Repeated failures end once, after an interval without one", "[gpu]") {
  RepeatedFailure<> failure;
  const Clock::time_point start{1h};
  CHECK_FALSE(failure.TakeRecovery(start));
  for (int i = 0; i <= 300; ++i) {
    (void)failure.Count(kOutOfDeviceMemory, start + i * 10ms);
    // Other memory is given in between.
    CHECK_FALSE(failure.TakeRecovery(start + i * 10ms + 1ms));
  }
  CHECK_FALSE(failure.TakeRecovery(start + 7s));
  const auto recovery = failure.TakeRecovery(start + 8s);
  REQUIRE(recovery);
  CHECK(recovery->count == 301);
  CHECK(recovery->period == 3s);
  CHECK_FALSE(failure.IsFailing());
  CHECK_FALSE(failure.TakeRecovery(start + 20s));
  // The next one is a first one again.
  const auto line = failure.Count(kOutOfDeviceMemory, start + 9s);
  REQUIRE(line);
  CHECK(line->count == 1);
}

REX_TEST_CASE("Many repeated failures reach the log as one line for each cause", "[gpu]") {
  rex::log::LogCaptureSink sink;
  auto guard = REX_LOGGER().AddSink(sink);
  RepeatedFailure<> failure;
  for (int i = 0; i < 1000; ++i) {
    failure.Write(kOutOfDeviceMemory, "repeated failure test, {} MB, {}", 4 + i, "memory");
  }
  failure.Write(kTooManyObjects, "repeated failure test, {}", "objects");
  REX_LOGGER().Flush();
  std::vector<rex::log::CapturedMessage> entries;
  sink.CopySince(0, entries);
  std::vector<std::string> texts;
  for (const auto& entry : entries) {
    if (entry.text.contains("repeated failure test")) {
      CHECK(entry.level == rex::log::Level::kError);
      texts.push_back(entry.text);
    }
  }
  CHECK(texts == std::vector<std::string>{"repeated failure test, 4 MB, memory",
                                          "repeated failure test, objects"});
}
