/**
 * @file        tests/unit/gpu/failed_creations_test.cpp
 * @brief       When a host object that could not be created is tried again.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#include <functional>

#include <rex/types.h>

#include "gpu/xenos/failed_creations.h"

namespace {

using rex::u32;
using rex::u64;
using rex::gpu::CreationFailure;
using Failed = rex::gpu::FailedCreations<u32, std::hash<u32>>;

}  // namespace

REX_TEST_CASE("Failed creations are kept apart by key and by reason", "[gpu]") {
  Failed failed;
  failed.Failed(1, CreationFailure::kOutOfMemory, 5000, 7);
  failed.Failed(2, CreationFailure::kOther, 5000, 7);
  CHECK(failed.MayTry(3, 5000, 7));
  CHECK_FALSE(failed.MayTry(1, 5000 + Failed::kPauseMs - 1, 7));
  CHECK(failed.MayTry(1, 5000 + Failed::kPauseMs, 7));
  CHECK(failed.MayTry(1, 5000, 8));
  CHECK_FALSE(failed.MayTry(2, 5000000, 8));

  failed.ForgetOutOfMemory();
  CHECK(failed.MayTry(1, 5000, 7));
  CHECK_FALSE(failed.MayTry(2, 5000, 7));
  failed.Created(2);
  CHECK(failed.MayTry(2, 5000, 7));
  CHECK(failed.GetCount() == 0);
}

REX_TEST_CASE("The number of remembered failed creations is bounded", "[gpu]") {
  Failed failed;
  for (u32 i = 0; i < 3 * Failed::kMaxCount; ++i) {
    failed.Failed(i, CreationFailure::kOther, u64{i}, 0);
    REQUIRE_FALSE(failed.MayTry(i, u64{i}, 0));
  }
  CHECK(failed.GetCount() <= Failed::kMaxCount);
}
