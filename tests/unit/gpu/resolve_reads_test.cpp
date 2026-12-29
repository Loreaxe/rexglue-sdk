/**
 * @file        tests/unit/gpu/resolve_reads_test.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#include <optional>

#include "gpu/xenos/readback_policy.h"
#include "gpu/xenos/resolve_reads.h"

using rex::u32;
using rex::gpu::ReadbackResolveMode;
using rex::gpu::ResolveRead;
using rex::gpu::ResolveReads;
using rex::gpu::readback::ApplyResolveRead;

REX_TEST_CASE("A stated resolve read is taken once, by the resolve that covers it", "[gpu]") {
  ResolveReads reads;
  CHECK(!reads.HasAny());
  CHECK(!reads.Take(0, 0x20000000).has_value());
  // The virtual address of physical memory names the same byte.
  reads.Expect(0xA0001000, ResolveRead::kPreviousResolve);
  CHECK(reads.HasAny());
  CHECK(!reads.Take(0x0000, 0x1000).has_value());
  CHECK(!reads.Take(0x1001, 0x1000).has_value());
  CHECK(reads.Take(0x0800, 0x0801) == ResolveRead::kPreviousResolve);
  CHECK(!reads.HasAny());
  CHECK(!reads.Take(0x0800, 0x0801).has_value());
}

REX_TEST_CASE("An address stated again keeps its place and its newest need", "[gpu]") {
  ResolveReads reads;
  reads.Expect(0x1000, ResolveRead::kThisResolve);
  for (u32 i = 0; i < ResolveReads::kCapacity * 2; ++i) {
    reads.Expect(0x2000, ResolveRead::kPreviousResolve);
  }
  reads.Expect(0x1000, ResolveRead::kPreviousResolve);
  CHECK(reads.Take(0x1000, 4) == ResolveRead::kThisResolve);
  CHECK(reads.Take(0x2000, 4) == ResolveRead::kPreviousResolve);
  CHECK(!reads.HasAny());
}

REX_TEST_CASE("One resolve takes every address in it", "[gpu]") {
  ResolveReads reads;
  reads.Expect(0x1000, ResolveRead::kPreviousResolve);
  reads.Expect(0x1100, ResolveRead::kThisResolve);
  reads.Expect(0x1200, ResolveRead::kPreviousResolve);
  CHECK(reads.Take(0x1000, 0x1000) == ResolveRead::kThisResolve);
  CHECK(!reads.HasAny());
}

REX_TEST_CASE("An address too many replaces the oldest", "[gpu]") {
  ResolveReads reads;
  for (u32 i = 0; i <= ResolveReads::kCapacity; ++i) {
    reads.Expect(0x1000 * (i + 1), ResolveRead::kThisResolve);
  }
  CHECK(!reads.Take(0x1000, 4).has_value());
  for (u32 i = 1; i <= ResolveReads::kCapacity; ++i) {
    CHECK(reads.Take(0x1000 * (i + 1), 4).has_value());
  }
  CHECK(!reads.HasAny());
}

REX_TEST_CASE("Draws are required until the resolve whose own data is read", "[gpu]") {
  ResolveReads reads;
  reads.Expect(0x1000, ResolveRead::kPreviousResolve);
  CHECK(!reads.ExpectsThisResolve());
  // Stated again with a newer need, and once more.
  reads.Expect(0x1000, ResolveRead::kThisResolve);
  reads.Expect(0x1000, ResolveRead::kThisResolve);
  CHECK(reads.ExpectsThisResolve());
  CHECK(!reads.Take(0x2000, 4).has_value());
  CHECK(reads.ExpectsThisResolve());
  CHECK(reads.Take(0x1000, 4) == ResolveRead::kThisResolve);
  CHECK(!reads.ExpectsThisResolve());
  // An address whose resolve never comes is forgotten when others replace it.
  reads.Expect(0x1000, ResolveRead::kThisResolve);
  for (u32 i = 0; i < ResolveReads::kCapacity; ++i) {
    reads.Expect(0x1000 * (i + 2), ResolveRead::kPreviousResolve);
  }
  CHECK(!reads.ExpectsThisResolve());
}

REX_TEST_CASE("A read stated with a command waits for the GPU to reach it", "[gpu]") {
  ResolveReads reads;
  // The virtual address of physical memory names the same command.
  reads.Expect(0x1000, ResolveRead::kThisResolve, 0xA0020040);
  // Older buffers: an older resolve of the same memory leaves it, and no older draw is required.
  reads.Reach(0x30000, 0x30400);
  reads.Reach(0x20000, 0x2003C);
  CHECK(!reads.HasAny());
  CHECK(!reads.ExpectsThisResolve());
  CHECK(!reads.Take(0x1000, 0x1000).has_value());
  reads.Reach(0x20000, 0x20040);
  CHECK(reads.ExpectsThisResolve());
  // The next statement of the address does not join the one that counts.
  reads.Expect(0x1000, ResolveRead::kPreviousResolve, 0x20080);
  CHECK(reads.Take(0x1000, 0x1000) == ResolveRead::kThisResolve);
  CHECK(!reads.HasAny());
  // A packet that is longer than the distance passes over the command.
  reads.Reach(0x20000, 0x200C0);
  CHECK(!reads.ExpectsThisResolve());
  CHECK(reads.Take(0x1000, 0x1000) == ResolveRead::kPreviousResolve);
}

REX_TEST_CASE("A stated read raises the readback mode of its resolve", "[gpu]") {
  using enum ReadbackResolveMode;
  CHECK(ApplyResolveRead(kDisabled, std::nullopt) == kDisabled);
  CHECK(ApplyResolveRead(kSome, std::nullopt) == kSome);
  CHECK(ApplyResolveRead(kDisabled, ResolveRead::kThisResolve) == kFull);
  CHECK(ApplyResolveRead(kFast, ResolveRead::kThisResolve) == kFull);
  CHECK(ApplyResolveRead(kDisabled, ResolveRead::kPreviousResolve) == kFast);
  CHECK(ApplyResolveRead(kSome, ResolveRead::kPreviousResolve) == kFast);
  CHECK(ApplyResolveRead(kFull, ResolveRead::kPreviousResolve) == kFull);
}
