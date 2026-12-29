/**
 * @file        tests/unit/gpu/frame_image_test.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include <array>

#include <rex/gpu/frame_image.h>

#include "rex_test.h"

REX_TEST_CASE("UnpackRGB10 rounds each channel to 8 bits and ignores the alpha", "[gpu]") {
  using rex::u8;
  std::array<u8, 4> out{};
  rex::gpu::UnpackRGB10(0xC0000000u, out.data());
  CHECK(out == std::array<u8, 4>{0, 0, 0, 255});
  rex::gpu::UnpackRGB10(0x3FFFFFFFu, out.data());
  CHECK(out == std::array<u8, 4>{255, 255, 255, 255});
  // 1023 in red, 512 in green and 2 in blue.
  rex::gpu::UnpackRGB10(1023u | (512u << 10) | (2u << 20), out.data());
  CHECK(out == std::array<u8, 4>{255, 128, 0, 255});
}
