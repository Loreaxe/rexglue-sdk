/**
 * @file        excrypt-overlay/excrypt_bn_mod.cpp
 * @brief       Montgomery multiplication and its word inverse for ExCrypt
 *
 * Our own code for the two functions that excrypt_bn.h declares under excrypt_bn_mod.cpp. It is
 * built in place of that file, whose origin has no known license. The method is the reduction of
 * P. Montgomery, Modular Multiplication Without Trial Division (1985), one word at a time.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "excrypt.h"

namespace {

using Wide = unsigned __int128;

/**
 * Adds factor * words to target, both least significant word first.
 *
 * @return The carry out of the last word.
 */
uint64_t AddProduct(uint64_t* target, const uint64_t* words, size_t count, uint64_t factor) {
  uint64_t carry = 0;
  for (size_t i = 0; i < count; ++i) {
    // The largest value is (2^64 - 1)^2 + 2 * (2^64 - 1) = 2^128 - 1, so this cannot overflow.
    const Wide sum = Wide{factor} * words[i] + target[i] + carry;
    target[i] = static_cast<uint64_t>(sum);
    carry = static_cast<uint64_t>(sum >> 64);
  }
  return carry;
}

/** Whether a >= b, both least significant word first. */
bool IsAtLeast(const uint64_t* a, const uint64_t* b, size_t count) {
  for (size_t i = count; i-- > 0;) {
    if (a[i] != b[i]) {
      return a[i] > b[i];
    }
  }
  return true;
}

}  // namespace

/**
 * Computes A * B * R^-1 modulo an odd modulus, with R = 2^(64 * modulus_size). All numbers are in
 * host words, least significant first.
 *
 * @param input_A The first factor, below the modulus.
 * @param input_B The second factor, below the modulus.
 * @param output_C Receives the product, below the modulus. It may be one of the inputs.
 * @param inverse What ExCryptBnQwNeModInv returns for the lowest word of the modulus.
 * @param modulus The odd modulus.
 * @param modulus_size The number of words in each number.
 */
void ExCryptBnQwNeModMul(const uint64_t* input_A, const uint64_t* input_B, uint64_t* output_C,
                         uint64_t inverse, const uint64_t* modulus, uint32_t modulus_size) {
  const size_t count = modulus_size;
  std::vector<uint64_t> product(2 * count);
  for (size_t i = 0; i < count; ++i) {
    product[i + count] = AddProduct(&product[i], input_A, count, input_B[i]);
  }

  // Each round adds the multiple of the modulus that clears the lowest word left. After count
  // rounds the low half is 0 and the high half is the product divided by R.
  uint64_t overflow = 0;
  for (size_t i = 0; i < count; ++i) {
    const uint64_t factor = 0 - product[i] * inverse;
    const uint64_t carry = AddProduct(&product[i], modulus, count, factor);
    const Wide sum = Wide{product[i + count]} + carry + overflow;
    product[i + count] = static_cast<uint64_t>(sum);
    overflow = static_cast<uint64_t>(sum >> 64);
  }

  // The result is below twice the modulus, so one subtraction is enough.
  const uint64_t* high = product.data() + count;
  if (overflow != 0 || IsAtLeast(high, modulus, count)) {
    uint64_t borrow = 0;
    for (size_t i = 0; i < count; ++i) {
      const Wide difference = Wide{high[i]} - modulus[i] - borrow;
      output_C[i] = static_cast<uint64_t>(difference);
      borrow = static_cast<uint64_t>(difference >> 64) & 1;
    }
  } else {
    std::copy_n(high, count, output_C);
  }
}

/**
 * Returns the inverse of an odd word modulo 2^64. An even word has none, and what comes back for it
 * has no meaning.
 */
uint64_t ExCryptBnQwNeModInv(uint64_t input) {
  // The square of an odd number is 1 modulo 8, so an odd word is its own inverse in the low 3 bits.
  // Each Newton step doubles the number of right bits: 6, 12, 24, 48, 96.
  uint64_t inverse = input;
  for (int step = 0; step < 5; ++step) {
    inverse *= 2 - input * inverse;
  }
  return inverse;
}
