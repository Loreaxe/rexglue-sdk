/**
 * @file        tests/unit/base/byte_swap_test.cpp
 * @brief       The copy and swap functions match a plain loop at every count and misalignment
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#include <catch2/benchmark/catch_benchmark.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <random>
#include <utility>
#include <vector>

#include <simde/x86/ssse3.h>

#include <rex/memory/endian.h>
#include <rex/types.h>

namespace {

constexpr size_t kGuard = 32;
constexpr u8 kFill = 0xCD;
constexpr size_t kAlignedBytes = 1600;
// Around one vector of 16 or 32 bytes and four of them, for elements of 2, 4 and 8 bytes.
constexpr std::array<size_t, 19> kCounts = {0,  1,  2,  3,  4,  5,  7,  8,  9, 15,
                                            16, 17, 31, 32, 33, 63, 64, 65, 70};
constexpr size_t kLargeBytes = size_t{1024} * 1024;

using CopyFn = void (*)(void*, const void*, size_t);

/** Reverses the bytes of every width byte element. */
std::vector<u8> ReferenceSwap(const std::vector<u8>& source, size_t width) {
  std::vector<u8> out(source.size());
  for (size_t i = 0; i + width <= source.size(); i += width) {
    for (size_t k = 0; k < width; ++k) {
      out[i + k] = source[i + width - 1 - k];
    }
  }
  return out;
}

/** Exchanges the two halves of every width byte element. */
std::vector<u8> ReferenceHalves(const std::vector<u8>& source, size_t width) {
  std::vector<u8> out = source;
  for (size_t i = 0; i + width <= out.size(); i += width) {
    for (size_t k = 0; k < width / 2; ++k) {
      std::swap(out[i + k], out[i + width / 2 + k]);
    }
  }
  return out;
}

struct SwapForm {
  const char* name;
  CopyFn unaligned;
  CopyFn aligned;
  size_t width;
  std::vector<u8> (*reference)(const std::vector<u8>&, size_t);
};

// Not constexpr, as the address of an imported function is no constant expression on Windows.
const SwapForm kSwap16 = {"16", rex::memory::copy_and_swap_16_unaligned,
                          rex::memory::copy_and_swap_16_aligned, 2, ReferenceSwap};
const SwapForm kSwap32 = {"32", rex::memory::copy_and_swap_32_unaligned,
                          rex::memory::copy_and_swap_32_aligned, 4, ReferenceSwap};
const SwapForm kSwap64 = {"64", rex::memory::copy_and_swap_64_unaligned,
                          rex::memory::copy_and_swap_64_aligned, 8, ReferenceSwap};
const SwapForm kSwap16In32 = {"16 in 32", rex::memory::copy_and_swap_16_in_32_unaligned,
                              rex::memory::copy_and_swap_16_in_32_aligned, 4, ReferenceHalves};

std::vector<u8> RandomBytes(size_t size) {
  std::mt19937 engine(0x5EED + static_cast<u32>(size));
  std::vector<u8> bytes(size);
  for (u8& byte : bytes) {
    byte = static_cast<u8>(engine());
  }
  return bytes;
}

void CheckUnaligned(const SwapForm& form) {
  for (const size_t count : kCounts) {
    const size_t size = count * form.width;
    const std::vector<u8> source_data = RandomBytes(size);
    const std::vector<u8> expected = form.reference(source_data, form.width);
    for (size_t source_offset = 0; source_offset < 16; ++source_offset) {
      for (size_t dest_offset = 0; dest_offset < 16; ++dest_offset) {
        std::vector<u8> source(kGuard + size + kGuard, 0);
        std::copy(source_data.begin(), source_data.end(), source.data() + source_offset);
        std::vector<u8> dest(kGuard + size + kGuard, kFill);
        form.unaligned(dest.data() + dest_offset, source.data() + source_offset, count);
        std::vector<u8> want(dest.size(), kFill);
        std::copy(expected.begin(), expected.end(), want.data() + dest_offset);
        INFO("form " << form.name << " count " << count << " source " << source_offset << " dest "
                     << dest_offset);
        REQUIRE(dest == want);
      }
    }
  }
}

void CheckAligned(const SwapForm& form) {
  for (const size_t count : kCounts) {
    const size_t size = count * form.width;
    const std::vector<u8> source_data = RandomBytes(size);
    const std::vector<u8> expected = form.reference(source_data, form.width);
    alignas(16) std::array<u8, kAlignedBytes> source{};
    alignas(16) std::array<u8, kAlignedBytes> dest{};
    dest.fill(kFill);
    std::copy(source_data.begin(), source_data.end(), source.data());
    form.aligned(dest.data(), source.data(), count);
    INFO("form " << form.name << " count " << count);
    REQUIRE(std::equal(expected.begin(), expected.end(), dest.data()));
    REQUIRE(std::all_of(dest.data() + size, dest.data() + dest.size(),
                        [](u8 byte) { return byte == kFill; }));
  }
}

/** A buffer past the caches' first level with an odd tail, compared as one bool to print no bytes.
 */
void CheckLarge(const SwapForm& form) {
  const size_t count = kLargeBytes / form.width + 7;
  const size_t size = count * form.width;
  const std::vector<u8> source_data = RandomBytes(size);
  const std::vector<u8> expected = form.reference(source_data, form.width);
  for (const size_t offset : {size_t{0}, size_t{1}, size_t{8}}) {
    std::vector<u8> source(offset + size);
    std::copy(source_data.begin(), source_data.end(), source.data() + offset);
    std::vector<u8> dest(size + kGuard, kFill);
    form.unaligned(dest.data(), source.data() + offset, count);
    INFO("form " << form.name << " source " << offset);
    const bool matches = std::equal(expected.begin(), expected.end(), dest.data());
    REQUIRE(matches);
    REQUIRE(std::all_of(dest.data() + size, dest.data() + dest.size(),
                        [](u8 byte) { return byte == kFill; }));
  }
}

/** A title may pass one buffer as both arguments of XeCryptBnQw_SwapDwQwLeBe. */
void CheckInPlace(const SwapForm& form) {
  for (const size_t count : kCounts) {
    const size_t size = count * form.width;
    const std::vector<u8> source_data = RandomBytes(size);
    const std::vector<u8> expected = form.reference(source_data, form.width);
    alignas(16) std::array<u8, kAlignedBytes> buffer{};
    INFO("form " << form.name << " count " << count);
    for (const size_t offset : {size_t{0}, size_t{8}}) {
      std::copy(source_data.begin(), source_data.end(), buffer.data() + offset);
      form.unaligned(buffer.data() + offset, buffer.data() + offset, count);
      REQUIRE(std::equal(expected.begin(), expected.end(), buffer.data() + offset));
    }
    std::copy(source_data.begin(), source_data.end(), buffer.data());
    form.aligned(buffer.data(), buffer.data(), count);
    REQUIRE(std::equal(expected.begin(), expected.end(), buffer.data()));
  }
}

/** The plain 16 byte shuffle loop that the 32 bit swap is timed against. */
void ShuffleLoop32(u8* dest, const u8* src, size_t size) {
  const simde__m128i indices =
      simde_mm_setr_epi8(3, 2, 1, 0, 7, 6, 5, 4, 11, 10, 9, 8, 15, 14, 13, 12);
  for (size_t i = 0; i + 16 <= size; i += 16) {
    simde_mm_storeu_si128(dest + i, simde_mm_shuffle_epi8(simde_mm_loadu_si128(src + i), indices));
  }
}

}  // namespace

REX_TEST_CASE("copy_and_swap_16 matches a plain loop", "[base][byte_swap]") {
  CheckUnaligned(kSwap16);
  CheckAligned(kSwap16);
  CheckLarge(kSwap16);
  CheckInPlace(kSwap16);
}

REX_TEST_CASE("copy_and_swap_32 matches a plain loop", "[base][byte_swap]") {
  CheckUnaligned(kSwap32);
  CheckAligned(kSwap32);
  CheckLarge(kSwap32);
  CheckInPlace(kSwap32);
}

REX_TEST_CASE("copy_and_swap_64 matches a plain loop", "[base][byte_swap]") {
  CheckUnaligned(kSwap64);
  CheckAligned(kSwap64);
  CheckLarge(kSwap64);
  CheckInPlace(kSwap64);
}

REX_TEST_CASE("copy_and_swap_16_in_32 swaps the halves of every word", "[base][byte_swap]") {
  CheckUnaligned(kSwap16In32);
  CheckAligned(kSwap16In32);
  CheckLarge(kSwap16In32);
  CheckInPlace(kSwap16In32);
}

REX_TEST_CASE("Copy128Aligned copies whole blocks", "[base][byte_swap]") {
  for (const size_t count : {size_t{0}, size_t{1}, size_t{3}, size_t{64}}) {
    const std::vector<u8> source_data = RandomBytes(count * 16);
    alignas(16) std::array<u8, kAlignedBytes> source{};
    alignas(16) std::array<u8, kAlignedBytes> dest{};
    dest.fill(kFill);
    std::copy(source_data.begin(), source_data.end(), source.data());
    rex::memory::Copy128Aligned(dest.data(), source.data(), count);
    INFO("count " << count);
    REQUIRE(std::equal(source_data.begin(), source_data.end(), dest.data()));
    REQUIRE(std::all_of(dest.data() + source_data.size(), dest.data() + dest.size(),
                        [](u8 byte) { return byte == kFill; }));
  }
}

REX_TEST_CASE("The 24 bit helpers load and store 3 byte values", "[base][byte_swap]") {
  constexpr std::array<u8, 3> kBytes = {0x12, 0x34, 0x56};
  REQUIRE(rex::memory::LoadUint24BE(kBytes.data()) == 0x123456);
  REQUIRE(rex::memory::LoadUint24LE(kBytes.data()) == 0x563412);
  std::array<u8, 3> stored{};
  rex::memory::StoreUint24LE(stored.data(), 0xFF563412);
  REQUIRE(stored == kBytes);
}

REX_TEST_CASE("copy_and_swap cost", "[base][byte_swap][benchmark]") {
  const std::vector<u8> source = RandomBytes(kLargeBytes);
  std::vector<u8> dest(kLargeBytes);
  constexpr size_t kPage = 4096;
  BENCHMARK("baseline: plain 16 byte shuffle loop, 4 KiB") {
    ShuffleLoop32(dest.data(), source.data(), kPage);
    return dest[0];
  };
  BENCHMARK("copy_and_swap_32_unaligned, 4 KiB") {
    rex::memory::copy_and_swap_32_unaligned(dest.data(), source.data(), kPage / 4);
    return dest[0];
  };
  BENCHMARK("copy_and_swap_16_unaligned, 4 KiB") {
    rex::memory::copy_and_swap_16_unaligned(dest.data(), source.data(), kPage / 2);
    return dest[0];
  };
  BENCHMARK("baseline: plain 16 byte shuffle loop, 1 MiB") {
    ShuffleLoop32(dest.data(), source.data(), kLargeBytes);
    return dest[0];
  };
  BENCHMARK("copy_and_swap_32_unaligned, 1 MiB") {
    rex::memory::copy_and_swap_32_unaligned(dest.data(), source.data(), kLargeBytes / 4);
    return dest[0];
  };
  // CopySwapBlock swaps one texel block of 8 bytes for each call.
  BENCHMARK("copy_and_swap_16_unaligned, 256 calls of 8 bytes") {
    for (size_t i = 0; i < 256; ++i) {
      rex::memory::copy_and_swap_16_unaligned(dest.data() + i * 8, source.data() + i * 8, 4);
    }
    return dest[0];
  };
  BENCHMARK("copy_and_swap_16_unaligned, 256 calls of 16 bytes") {
    for (size_t i = 0; i < 256; ++i) {
      rex::memory::copy_and_swap_16_unaligned(dest.data() + i * 16, source.data() + i * 16, 8);
    }
    return dest[0];
  };
}
