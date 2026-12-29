/**
 * @file        tests/unit/base/float_parse_test.cpp
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#include <rex/platform.h>

// Compares portable_float_from_chars with std::from_chars, so it needs a host that has both.
#if REX_PLATFORM_LINUX

#include <bit>
#include <cerrno>
#include <charconv>
#include <string>
#include <string_view>
#include <vector>

#include <rex/string/numeric.h>
#include <rex/types.h>

namespace {

template <typename T, typename Bits>
void CheckSame(std::string_view text) {
  CAPTURE(text);
  const char* const first = text.data();
  const char* const last = first + text.size();
  T expected = 42;
  T actual = 42;
  const auto want = std::from_chars(first, last, expected, std::chars_format::general);
  errno = EDOM;
  const auto got = rex::string::detail::portable_float_from_chars(first, last, actual);
  CHECK(errno == EDOM);
  CHECK(got.ec == want.ec);
  CHECK(got.ptr - first == want.ptr - first);
  CHECK(std::bit_cast<Bits>(actual) == std::bit_cast<Bits>(expected));
}

}  // namespace

REX_TEST_CASE("The portable float parser reads the same as std::from_chars", "[base][string]") {
  const std::vector<std::string> texts = {
      "", "-", "+1", " 1", "\t1", "abc", ".", "0", "-0", "1", "1.5", "-2.25e3", ".5", "5.", "1,5",
      "1.5abc", "1e", "1e+", "3.4028235e38", "1e39", "-1e39", "1e400", "1e-400",
      // Subnormal as f32, then as f64.
      "1e-40", "-1.4e-45", "4.9e-324", "0x10", "-0X10", "0x", "00x1", "inf", "-infinity",
      // Around and above the size of the buffer on the stack.
      "0." + std::string(125, '1'), "0." + std::string(126, '1'),
      "1." + std::string(400, '3') + "e2", "2.5" + std::string(300, ' ')};
  for (const std::string& text : texts) {
    CheckSame<f32, u32>(text);
    CheckSame<f64, u64>(text);
  }
}

#endif
