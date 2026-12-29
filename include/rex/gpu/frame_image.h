/**
 * @file        rex/gpu/frame_image.h
 * @brief       A finished title frame in host memory.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <span>
#include <vector>

#include <rex/types.h>

namespace rex::gpu {

/** A picture with rows from top to bottom, 4 bytes a pixel in the order R, G, B and 255. */
struct FrameImage {
  u32 width = 0;
  u32 height = 0;
  std::vector<u8> pixels; /**< width * height * 4 bytes, with no padding between the rows. */
};

/**
 * Converts a pixel with 10 bits a channel, red in the lowest bits, to the 4 bytes of FrameImage.
 *
 * @param pixel The packed pixel. Its 2 highest bits are ignored.
 * @param out Receives R, G, B and 255.
 */
constexpr void UnpackRGB10(u32 pixel, u8* out) {
  for (u32 i = 0; i < 3; ++i) {
    out[i] = static_cast<u8>((((pixel >> (i * 10)) & 0x3FF) * 255 + 511) / 1023);
  }
  out[3] = 255;
}

/**
 * Converts a row or a whole picture of such pixels.
 *
 * @param pixels The packed pixels.
 * @param out Receives 4 bytes for each pixel.
 */
constexpr void UnpackRGB10(std::span<const u32> pixels, u8* out) {
  for (const u32 pixel : pixels) {
    UnpackRGB10(pixel, out);
    out += 4;
  }
}

}  // namespace rex::gpu
