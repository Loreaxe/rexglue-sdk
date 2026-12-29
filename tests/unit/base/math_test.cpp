/**
 * @file        tests/unit/base/math_test.cpp
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#include <algorithm>
#include <concepts>
#include <limits>

#include <rex/math.h>
#include <rex/bit.h>
#include <rex/types.h>

REX_TEST_CASE("lzcnt counts leading zero bits at every width", "[base][math]") {
  CHECK(rex::lzcnt(u8{0}) == 8);
  CHECK(rex::lzcnt(u8{1}) == 7);
  CHECK(rex::lzcnt(u8{0x10}) == 3);
  CHECK(rex::lzcnt(u8{0x80}) == 0);
  CHECK(rex::lzcnt(u16{0}) == 16);
  CHECK(rex::lzcnt(u16{1}) == 15);
  CHECK(rex::lzcnt(u16{0x00F0}) == 8);
  CHECK(rex::lzcnt(u16{0x8000}) == 0);
  CHECK(rex::lzcnt(u32{0}) == 32);
  CHECK(rex::lzcnt(u32{1}) == 31);
  CHECK(rex::lzcnt(u32{0x00010000}) == 15);
  CHECK(rex::lzcnt(u32{0x80000000}) == 0);
  CHECK(rex::lzcnt(u64{0}) == 64);
  CHECK(rex::lzcnt(u64{1}) == 63);
  CHECK(rex::lzcnt(u64{0x0000000100000000}) == 31);
  CHECK(rex::lzcnt(u64{0x8000000000000000}) == 0);
}

REX_TEST_CASE("tzcnt counts trailing zero bits at every width", "[base][math]") {
  CHECK(rex::tzcnt(u8{0}) == 8);
  CHECK(rex::tzcnt(u8{1}) == 0);
  CHECK(rex::tzcnt(u8{0x18}) == 3);
  CHECK(rex::tzcnt(u8{0x80}) == 7);
  CHECK(rex::tzcnt(u16{0}) == 16);
  CHECK(rex::tzcnt(u16{0x0100}) == 8);
  CHECK(rex::tzcnt(u16{0x8000}) == 15);
  CHECK(rex::tzcnt(u32{0}) == 32);
  CHECK(rex::tzcnt(u32{0x00010000}) == 16);
  CHECK(rex::tzcnt(u32{0x80000000}) == 31);
  CHECK(rex::tzcnt(u64{0}) == 64);
  CHECK(rex::tzcnt(u64{0x0000000100000000}) == 32);
  CHECK(rex::tzcnt(u64{0x8000000000000000}) == 63);
}

REX_TEST_CASE("signed overloads read the value as unsigned", "[base][math]") {
  CHECK(rex::lzcnt(i8{-1}) == 0);
  CHECK(rex::lzcnt(i16{1}) == 15);
  CHECK(rex::lzcnt(i32{1}) == 31);
  CHECK(rex::lzcnt(i64{-1}) == 0);
  CHECK(rex::tzcnt(i8{0}) == 8);
  CHECK(rex::tzcnt(i16{-32768}) == 15);
  CHECK(rex::tzcnt(i32{-2}) == 1);
  CHECK(rex::tzcnt(i64{0}) == 64);
}

REX_TEST_CASE("bit_scan_forward finds the lowest set bit", "[base][math]") {
  u32 index = 0;
  CHECK_FALSE(rex::bit_scan_forward(u32{0}, &index));
  CHECK(rex::bit_scan_forward(u32{0x10}, &index));
  CHECK(index == 4);
  CHECK(rex::bit_scan_forward(u32{0x80000000}, &index));
  CHECK(index == 31);
  CHECK_FALSE(rex::bit_scan_forward(u64{0}, &index));
  CHECK(rex::bit_scan_forward(u64{1} << 40, &index));
  CHECK(index == 40);
  CHECK(rex::bit_scan_forward(i32{-1}, &index));
  CHECK(index == 0);
  CHECK(rex::bit_scan_forward(i64{-8}, &index));
  CHECK(index == 3);
}

REX_TEST_CASE("mul_div keeps the exact quotient of a product past u64", "[base][math]") {
  CHECK(rex::mul_div(u64{1} << 62, 12, 8) == 0x6000000000000000);
  CHECK(rex::mul_div(std::numeric_limits<u64>::max(), 3, 4) == 0xBFFFFFFFFFFFFFFF);
}

REX_TEST_CASE("mul_div saturates a quotient past u64", "[base][math]") {
  CHECK(rex::mul_div(u64{1} << 63, 4, 2) == std::numeric_limits<u64>::max());
}

REX_TEST_CASE("mul_div divides by a denominator with its top bit set", "[base][math]") {
  CHECK(rex::mul_div(std::numeric_limits<u64>::max(), 0x8000000000000001, 0x8000000000000003) ==
        0xFFFFFFFFFFFFFFFB);
}

REX_TEST_CASE("mul_div keeps the largest quotient that fits", "[base][math]") {
  constexpr u64 kDenominator = 0x123456789;
  CHECK(rex::mul_div(u64{1} << 63, 2 * (kDenominator - 1), kDenominator) == 0xFFFFFFFF1EFFFFFF);
}

REX_TEST_CASE("mul_div saturates when the high half reaches the denominator", "[base][math]") {
  constexpr u64 kDenominator = 0x123456789;
  CHECK(rex::mul_div(u64{1} << 63, 2 * kDenominator, kDenominator) ==
        std::numeric_limits<u64>::max());
}

REX_TEST_CASE("mul_div by a denominator of 1 is the product", "[base][math]") {
  CHECK(rex::mul_div(0xFFFFFFFF, 0xFFFFFFFF, 1) == 0xFFFFFFFE00000001);
}

static_assert(rex::mul_div(u64{1} << 62, 12, 8) == 0x6000000000000000);

REX_TEST_CASE("mul_div matches plain arithmetic for small ratios", "[base][math]") {
  CHECK(rex::mul_div(1'000'003, 5, 1) == 5'000'015);
  CHECK(rex::mul_div(1'000'003, 1, 20) == 50'000);
}

REX_TEST_CASE("RoundUp leaves 0 at 0 as RoundUpPow2 does", "[base][math]") {
  CHECK(rex::RoundUp(0u, 16u) == 0u);
  CHECK(rex::RoundUpPow2(0u, 16u) == 0u);
  CHECK(rex::RoundUp(1u, 16u) == 16u);
  CHECK(rex::RoundUp(33u, 16u) == 48u);
  CHECK(rex::RoundUp(48u, 16u) == 48u);
  CHECK(rex::RoundUp(10u, 3u) == 12u);
}

REX_TEST_CASE("RoundUpNonZero turns 0 into 1 multiple", "[base][math]") {
  CHECK(rex::RoundUpNonZero(0u, 16u) == 16u);
  CHECK(rex::RoundUpNonZero(1u, 16u) == 16u);
  CHECK(rex::RoundUpNonZero(48u, 16u) == 48u);
  CHECK(rex::RoundUpNonZero(10u, 3u) == 12u);
}

namespace {

/** Every pair of 8 bit values against the same sum and difference in 32 bits. */
template <std::integral T>
void CheckSaturationOfAllPairs() {
  constexpr i32 kLowest = std::numeric_limits<T>::min();
  constexpr i32 kHighest = std::numeric_limits<T>::max();
  i32 wrong_sums = 0;
  i32 wrong_differences = 0;
  for (i32 a = kLowest; a <= kHighest; ++a) {
    for (i32 b = kLowest; b <= kHighest; ++b) {
      const i32 sum = std::clamp(a + b, kLowest, kHighest);
      const i32 difference = std::clamp(a - b, kLowest, kHighest);
      wrong_sums += rex::SatAdd(static_cast<T>(a), static_cast<T>(b)) != sum;
      wrong_differences += rex::SatSub(static_cast<T>(a), static_cast<T>(b)) != difference;
    }
  }
  CHECK(wrong_sums == 0);
  CHECK(wrong_differences == 0);
}

/** The sums and differences at and one past both limits of T. */
template <std::integral T>
void CheckSaturationAtLimits() {
  constexpr T kLowest = std::numeric_limits<T>::min();
  constexpr T kHighest = std::numeric_limits<T>::max();
  constexpr T kOne{1};
  CHECK(rex::SatAdd(kHighest, T{0}) == kHighest);
  CHECK(rex::SatAdd(kHighest, kOne) == kHighest);
  CHECK(rex::SatAdd(kOne, kHighest) == kHighest);
  CHECK(rex::SatAdd(kHighest, kHighest) == kHighest);
  CHECK(rex::SatAdd(static_cast<T>(kHighest - 1), kOne) == kHighest);
  CHECK(rex::SatAdd(kLowest, kOne) == static_cast<T>(kLowest + 1));
  CHECK(rex::SatSub(kLowest, T{0}) == kLowest);
  CHECK(rex::SatSub(kLowest, kOne) == kLowest);
  CHECK(rex::SatSub(kLowest, kHighest) == kLowest);
  CHECK(rex::SatSub(static_cast<T>(kLowest + 1), kOne) == kLowest);
  CHECK(rex::SatSub(kHighest, kOne) == static_cast<T>(kHighest - 1));
  CHECK(rex::SatSub(kHighest, kHighest) == T{0});
  if constexpr (std::signed_integral<T>) {
    constexpr T kMinusOne{-1};
    CHECK(rex::SatAdd(kLowest, kMinusOne) == kLowest);
    CHECK(rex::SatAdd(kLowest, kLowest) == kLowest);
    CHECK(rex::SatAdd(kLowest, kHighest) == kMinusOne);
    CHECK(rex::SatSub(kHighest, kMinusOne) == kHighest);
    CHECK(rex::SatSub(T{0}, kLowest) == kHighest);
    CHECK(rex::SatSub(kMinusOne, kLowest) == kHighest);
  }
}

static_assert(rex::SatAdd(u32{0xFFFFFFFF}, u32{2}) == 0xFFFFFFFF);
static_assert(rex::SatSub(u32{1}, u32{2}) == 0);
static_assert(rex::SatAdd(i32{0x7FFFFFFF}, i32{1}) == 0x7FFFFFFF);
static_assert(rex::SatSub(std::numeric_limits<i32>::min(), i32{1}) ==
              std::numeric_limits<i32>::min());

}  // namespace

REX_TEST_CASE("SatAdd and SatSub clamp every pair of 8 bit values", "[base][math]") {
  CheckSaturationOfAllPairs<u8>();
  CheckSaturationOfAllPairs<i8>();
}

REX_TEST_CASE("SatAdd and SatSub stop at the limits of every width", "[base][math]") {
  CheckSaturationAtLimits<u16>();
  CheckSaturationAtLimits<i16>();
  CheckSaturationAtLimits<u32>();
  CheckSaturationAtLimits<i32>();
  CheckSaturationAtLimits<u64>();
  CheckSaturationAtLimits<i64>();
}
