/**
 * @file        base/byte_swap.cpp
 * @brief       Block copies that swap the bytes or the halves of every element
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include <rex/memory/endian.h>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include <simde/x86/ssse3.h>
#if defined(__AVX2__)
#include <simde/x86/avx2.h>
#endif

#include <rex/assert.h>
#include <rex/types.h>

namespace rex::memory {

namespace {

// Every swap here moves the byte at index i of a buffer to index i ^ flip, with one flip for the
// whole buffer. Reversing an element of N bytes is flip N - 1, exchanging the 16 bit halves of a
// 32 bit element is flip 2. A flip below 16 never leaves its 16 byte lane, so one shuffle does it.

struct Vector16 {
  using Type = simde__m128i;
  static Type Load(const u8* in) { return simde_mm_loadu_si128(in); }
  static void Store(u8* out, Type value) { simde_mm_storeu_si128(out, value); }
  static Type Shuffle(Type value, Type indices) { return simde_mm_shuffle_epi8(value, indices); }
};

#if defined(__AVX2__)
struct Vector32 {
  using Type = simde__m256i;
  static Type Load(const u8* in) { return simde_mm256_loadu_si256(in); }
  static void Store(u8* out, Type value) { simde_mm256_storeu_si256(out, value); }
  static Type Shuffle(Type value, Type indices) { return simde_mm256_shuffle_epi8(value, indices); }
};
#endif

/** Shuffle control for a vector of kSize bytes, with the indices relative to each 16 byte lane. */
template <size_t kSize, size_t kFlip>
consteval std::array<u8, kSize> MakeShuffleIndices() {
  static_assert(kFlip < 16);
  std::array<u8, kSize> indices{};
  for (size_t i = 0; i < kSize; ++i) {
    indices[i] = static_cast<u8>((i % 16) ^ kFlip);
  }
  return indices;
}

template <size_t kSize, size_t kFlip>
constexpr std::array<u8, kSize> kShuffleIndices = MakeShuffleIndices<kSize, kFlip>();

/**
 * Swaps whole steps of kVectors vectors.
 *
 * Each vector is stored before the next one is loaded, so dest may be the same buffer as src.
 *
 * @return Bytes done, the largest multiple of the step that fits in size.
 */
template <typename Vector, size_t kVectors, size_t kFlip>
size_t SwapVectors(u8* out, const u8* in, size_t size) {
  constexpr size_t kVectorSize = sizeof(typename Vector::Type);
  constexpr size_t kStep = kVectorSize * kVectors;
  const auto indices = Vector::Load(kShuffleIndices<kVectorSize, kFlip>.data());
  size_t done = 0;
  for (; size - done >= kStep; done += kStep) {
    for (size_t i = done; i < done + kStep; i += kVectorSize) {
      Vector::Store(out + i, Vector::Shuffle(Vector::Load(in + i), indices));
    }
  }
  return done;
}

/** Swaps one element the way the shuffle with the same flip does. */
template <typename T, size_t kFlip>
T SwapElement(T value) {
  if constexpr (kFlip == sizeof(T) - 1) {
    return byte_swap(value);
  } else {
    static_assert(sizeof(T) == 4 && kFlip == 2, "Only the halves of 32 bits have a scalar form");
    return std::rotl(value, 16);
  }
}

/** Copies count elements of type T from in to out with the bytes moved by kFlip. */
template <typename T, size_t kFlip>
void SwapCopy(void* dest, const void* src, size_t count) {
  auto* out = static_cast<u8*>(dest);
  const auto* in = static_cast<const u8*>(src);
  const size_t size = count * sizeof(T);
  size_t done = 0;
#if defined(__AVX2__)
  done += SwapVectors<Vector32, 4, kFlip>(out, in, size);
#else
  done += SwapVectors<Vector16, 4, kFlip>(out, in, size);
#endif
  done += SwapVectors<Vector16, 1, kFlip>(out + done, in + done, size - done);
  for (; done < size; done += sizeof(T)) {
    store<T>(out + done, SwapElement<T, kFlip>(load<T>(in + done)));
  }
}

/** The aligned forms run the same code, as unaligned moves cost nothing extra on aligned data. */
void AssertAligned([[maybe_unused]] const void* dest, [[maybe_unused]] const void* src) {
  REX_ASSERT(reinterpret_cast<uintptr_t>(dest) % 16 == 0);
  REX_ASSERT(reinterpret_cast<uintptr_t>(src) % 16 == 0);
}

}  // namespace

void Copy128Aligned(void* dest, const void* src, size_t count) {
  AssertAligned(dest, src);
  std::memmove(dest, src, count * 16);
}

void copy_and_swap_16_aligned(void* dest, const void* src, size_t count) {
  AssertAligned(dest, src);
  SwapCopy<u16, 1>(dest, src, count);
}

void copy_and_swap_16_unaligned(void* dest, const void* src, size_t count) {
  SwapCopy<u16, 1>(dest, src, count);
}

void copy_and_swap_32_aligned(void* dest, const void* src, size_t count) {
  AssertAligned(dest, src);
  SwapCopy<u32, 3>(dest, src, count);
}

void copy_and_swap_32_unaligned(void* dest, const void* src, size_t count) {
  SwapCopy<u32, 3>(dest, src, count);
}

void copy_and_swap_64_aligned(void* dest, const void* src, size_t count) {
  AssertAligned(dest, src);
  SwapCopy<u64, 7>(dest, src, count);
}

void copy_and_swap_64_unaligned(void* dest, const void* src, size_t count) {
  SwapCopy<u64, 7>(dest, src, count);
}

void copy_and_swap_16_in_32_aligned(void* dest, const void* src, size_t count) {
  AssertAligned(dest, src);
  SwapCopy<u32, 2>(dest, src, count);
}

void copy_and_swap_16_in_32_unaligned(void* dest, const void* src, size_t count) {
  SwapCopy<u32, 2>(dest, src, count);
}

}  // namespace rex::memory
