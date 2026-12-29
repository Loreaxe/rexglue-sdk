/**
 * @file        tests/unit/base/tracy_capture_test.cpp
 * @brief       A Tracy capture that the program records of itself
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#ifdef REXGLUE_TRACY_INGAME

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <rex/types.h>
#include <rex/utility.h>

// The build takes the macro from the tests, because rex/platform/perf.h would use Tracy.
#ifndef TRACY_ENABLE
#define TRACY_ENABLE
#endif
#include <tracy/Tracy.hpp>

#include <rex_tracy_capture.h>

namespace {

RexTracyCaptureStatus Status() {
  RexTracyCaptureStatus status{};
  RexTracyCaptureGetStatus(&status);
  return status;
}

template <typename Ready>
bool WaitFor(Ready ready) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
  while (!ready()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return true;
}

void RunZones(int count) {
  for (int i = 0; i < count; ++i) {
    ZoneScopedN("captured zone");
    FrameMark;
  }
}

}  // namespace

REX_TEST_CASE("A program records, reads and saves its own Tracy capture", "[base][tracy]") {
  CHECK(RexTracyCaptureStart(0, 0) == 0);
  tracy::StartupProfiler();
  const rex::ScopeGuard cleanup([] {
    RexTracyCaptureDiscard();
    tracy::ShutdownProfiler();
  });
  REQUIRE(RexTracyCaptureStart(0, 0) == 1);
  CHECK(RexTracyCaptureIsLive() == 1);
  REQUIRE(WaitFor([] { return Status().state == REX_TRACY_CAPTURE_LIVE; }));
  CHECK(RexTracyCaptureStart(0, 0) == 0);
  REQUIRE(WaitFor([] {
    RunZones(10);
    return Status().zones >= 100;
  }));

  RexTracyCaptureStop();
  CHECK(RexTracyCaptureIsLive() == 0);
  const RexTracyCaptureStatus stopped = Status();
  CHECK(stopped.state == REX_TRACY_CAPTURE_STOPPED);
  CHECK(stopped.failure == 0);
  CHECK(stopped.frames > 0);

  std::array<int16_t, 64> locations{};
  std::array<uint64_t, 64> counts{};
  std::array<int64_t, 64> total{}, shortest{}, longest{}, median{}, p95{}, self{};
  const uint32_t rows = RexTracyGetZoneStats(
      static_cast<uint32_t>(locations.size()), locations.data(), counts.data(), total.data(),
      shortest.data(), longest.data(), median.data(), p95.data(), self.data());
  bool found = false;
  for (uint32_t row = 0; row < rows; ++row) {
    char name[64]{}, function[64]{}, file[256]{};
    uint32_t line = 0, color = 0;
    REQUIRE(RexTracyGetSourceLocation(locations[row], name, sizeof(name), function,
                                      sizeof(function), file, sizeof(file), &line, &color) == 1);
    if (std::string_view(name) == "captured zone") {
      found = true;
      CHECK(counts[row] >= 100);
    }
  }
  CHECK(found);

  const auto path = std::filesystem::temp_directory_path() / "rex_tracy_capture_test.tracy";
  CHECK(RexTracyCaptureSave(path.string().c_str()) == 1);
  std::error_code error;
  CHECK(std::filesystem::file_size(path, error) > 0);
  std::filesystem::remove(path, error);

  RexTracyCaptureDiscard();
  CHECK(Status().state == REX_TRACY_CAPTURE_NONE);
}

#endif
