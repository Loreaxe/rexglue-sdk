/**
 * @file        tests/unit/gpu/fixed16_code_test.cpp
 * @brief       The numbers that generated code stores in 16 bit fixed point render targets and
 * reads from them.
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <span>
#include <string>
#include <utility>
#include <vector>
#include <rex/types.h>
#include <rex/xenos/format.h>
#include <rex/xenos/ucode.h>
#include <SPIRV/GLSL.std.450.h>
#include "gpu/xenos/pipeline/shader/spirv.h"
#include "gpu/xenos/pipeline/shader/spirv_translator.h"
#include "gpu/xenos/shaders/vulkan_spirv/resolve_full_128bpp_cs.h"
#include "gpu/xenos/shaders/vulkan_spirv/resolve_full_16bpp_cs.h"
#include "gpu/xenos/shaders/vulkan_spirv/resolve_full_32bpp_cs.h"
#include "gpu/xenos/shaders/vulkan_spirv/resolve_full_64bpp_cs.h"
#include "gpu/xenos/shaders/vulkan_spirv/resolve_full_8bpp_cs.h"
#include "shader_translate_fixture.h"

namespace {

/** The bits of the four components of a value. A scalar fills all of them. */
using Lanes = std::array<u32, 4>;

f32 AsFloat(u32 bits) {
  return std::bit_cast<f32>(bits);
}
u32 AsBits(f32 value) {
  return std::bit_cast<u32>(value);
}

/**
 * Calculates what the instructions of a SPIR-V module give for one input. The result of an
 * instruction that the arithmetic of the formats does not use counts as the input.
 */
class Arithmetic {
 public:
  explicit Arithmetic(std::span<const u32> words) : words_(words) {
    for (size_t i = 5; i < words.size() && (words[i] >> 16); i += words[i] >> 16) {
      const spv::Op op = GetOp(i);
      switch (op) {
        case spv::Op::OpConstant:
        case spv::Op::OpConstantComposite:
        case spv::Op::OpCompositeConstruct:
        case spv::Op::OpExtInst:
        case spv::Op::OpBitcast:
        case spv::Op::OpConvertFToS:
        case spv::Op::OpConvertSToF:
        case spv::Op::OpFAdd:
        case spv::Op::OpFMul:
        case spv::Op::OpVectorTimesScalar:
        case spv::Op::OpSelect:
        case spv::Op::OpIsNan:
        case spv::Op::OpFOrdLessThan:
        case spv::Op::OpBitFieldSExtract:
        case spv::Op::OpShiftRightArithmetic:
          results_[words[i + 2]] = i;
          order_.push_back(i);
          break;
        default:
          break;
      }
    }
  }

  /** Returns the stored integers and the color of each place that packs a color. */
  std::vector<std::pair<u32, u32>> Packed() const {
    std::vector<std::pair<u32, u32>> ids;
    for (const size_t i : order_) {
      if (GetOp(i) != spv::Op::OpConvertFToS) {
        continue;
      }
      // The color or 0 for no number, clamped, scaled and rounded.
      u32 id = words_[i + 3];
      const auto step = [&](spv::Op op, size_t operand) {
        const auto it = results_.find(id);
        const bool found = id && it != results_.end() && GetOp(it->second) == op;
        id = found ? words_[it->second + operand] : 0;
      };
      step(spv::Op::OpFAdd, 3);
      step(spv::Op::OpVectorTimesScalar, 3);
      step(spv::Op::OpExtInst, 5);
      step(spv::Op::OpSelect, 5);
      if (id) {
        ids.emplace_back(words_[i + 2], id);
      }
    }
    return ids;
  }

  /** Returns the scaled floats of sign extended 16 bit integers, after a clamp that follows. */
  std::vector<u32> Unpacked() const {
    std::vector<u32> ids;
    for (const size_t i : order_) {
      if ((GetOp(i) == spv::Op::OpFMul || GetOp(i) == spv::Op::OpVectorTimesScalar) &&
          (IsFixed16(words_[i + 3]) || IsFixed16(words_[i + 4]))) {
        u32 id = words_[i + 2];
        for (const size_t j : order_) {
          if (GetOp(j) == spv::Op::OpExtInst && (words_[j] >> 16) > 6 &&
              (words_[j + 5] == id || words_[j + 6] == id)) {
            id = words_[j + 2];
          }
        }
        ids.push_back(id);
      }
    }
    return ids;
  }

  /** Calculates a result, with the input in the place of input_id. */
  Lanes Evaluate(u32 id, const Lanes& input, u32 input_id = 0) const {
    const auto it = results_.find(id);
    if (id == input_id || it == results_.end()) {
      return input;
    }
    const size_t i = it->second;
    const auto operand = [&](size_t index) {
      return Evaluate(words_[i + 3 + index], input, input_id);
    };
    const auto each = [](const std::function<u32(size_t)>& function) {
      Lanes lanes;
      for (size_t lane = 0; lane < lanes.size(); ++lane) {
        lanes[lane] = function(lane);
      }
      return lanes;
    };
    if (GetOp(i) == spv::Op::OpConstant) {
      return each([&](size_t) { return words_[i + 3]; });
    }
    if (GetOp(i) == spv::Op::OpConstantComposite || GetOp(i) == spv::Op::OpCompositeConstruct) {
      const size_t count = (words_[i] >> 16) - 3;
      if (GetOp(i) == spv::Op::OpCompositeConstruct && !IsOp(words_[i + 3], spv::Op::OpConstant)) {
        return input;
      }
      return each([&](size_t lane) { return operand(std::min(lane, count - 1))[lane]; });
    }
    if (GetOp(i) == spv::Op::OpExtInst) {
      const u32 function = words_[i + 4];
      if (function != GLSLstd450FClamp && function != GLSLstd450NClamp &&
          function != GLSLstd450FMax && function != GLSLstd450NMax) {
        return input;
      }
      const Lanes value = operand(2);
      const Lanes low = operand(3);
      const bool is_clamp = function == GLSLstd450FClamp || function == GLSLstd450NClamp;
      const Lanes high = is_clamp ? operand(4) : Lanes{};
      return each([&](size_t lane) {
        const f32 at_least = std::max(AsFloat(value[lane]), AsFloat(low[lane]));
        return AsBits(is_clamp ? std::min(at_least, AsFloat(high[lane])) : at_least);
      });
    }
    const Lanes a = operand(0);
    const Lanes b = (words_[i] >> 16) > 4 ? operand(1) : Lanes{};
    const Lanes c = (words_[i] >> 16) > 5 ? operand(2) : Lanes{};
    return each([&](size_t lane) -> u32 {
      switch (GetOp(i)) {
        case spv::Op::OpConvertFToS:
          return static_cast<u32>(static_cast<i32>(AsFloat(a[lane])));
        case spv::Op::OpConvertSToF:
          return AsBits(static_cast<f32>(static_cast<i32>(a[lane])));
        case spv::Op::OpFAdd:
          return AsBits(AsFloat(a[lane]) + AsFloat(b[lane]));
        case spv::Op::OpFMul:
        case spv::Op::OpVectorTimesScalar:
          return AsBits(AsFloat(a[lane]) * AsFloat(b[lane]));
        case spv::Op::OpSelect:
          return a[lane] ? b[lane] : c[lane];
        case spv::Op::OpIsNan:
          return std::isnan(AsFloat(a[lane]));
        case spv::Op::OpFOrdLessThan:
          return AsFloat(a[lane]) < AsFloat(b[lane]);
        case spv::Op::OpBitFieldSExtract:
          return static_cast<u32>(static_cast<i32>(a[lane] << (32 - b[lane] - c[lane])) >>
                                  (32 - c[lane]));
        case spv::Op::OpShiftRightArithmetic:
          return static_cast<u32>(static_cast<i32>(a[lane]) >> b[lane]);
        default:
          return a[lane];
      }
    });
  }

 private:
  spv::Op GetOp(size_t i) const { return static_cast<spv::Op>(words_[i] & 0xFFFF); }

  bool IsOp(u32 id, spv::Op op) const {
    const auto it = results_.find(id);
    return it != results_.end() && GetOp(it->second) == op;
  }

  /** Reports whether a value is a float made from the high or the low half of a dword. */
  bool IsFixed16(u32 id) const {
    const auto it = results_.find(id);
    if (it == results_.end() || GetOp(it->second) != spv::Op::OpConvertSToF) {
      return false;
    }
    const auto source = results_.find(words_[it->second + 3]);
    if (source == results_.end()) {
      return false;
    }
    const spv::Op op = GetOp(source->second);
    const size_t width = op == spv::Op::OpBitFieldSExtract       ? 5
                         : op == spv::Op::OpShiftRightArithmetic ? 4
                                                                 : 0;
    return width && Evaluate(words_[source->second + width], {})[0] == 16;
  }

  std::span<const u32> words_;
  std::map<u32, size_t> results_;
  std::vector<size_t> order_;
};

/** Translates a pixel shader that blends color 0 on the interlock path in a format. */
std::vector<u32> TranslateInterlock(rex::xenos::ColorRenderTargetFormat format) {
  rex::test::SPIRVTranslateOptions options;
  options.fsi = true;
  options.edit_modification = [format](rex::gpu::SPIRVShaderTranslator::Modification& m) {
    m.pixel_interlock.msaa_samples =
        rex::gpu::SPIRVShaderTranslator::EncodeInterlockMSAASamples(rex::xenos::MSAASamples::k1X);
    m.pixel_interlock.rt_formats_baked = 1;
    m.pixel_interlock.rt0_format = std::to_underlying(format);
  };
  // One exec with max oC0, r0, r0, which ends the shader.
  namespace ucode = rex::xenos::ucode;
  const std::array<u32, 6> words = {
      1 | (1 << 12),
      u32{std::to_underlying(ucode::ControlFlowOpcode::kExecEnd)} << 12,
      0,
      (1 << 15) | (0b1111 << 16),
      0,
      (u32{std::to_underlying(ucode::AluVectorOpcode::kMax)} << 24) | (u32{0b111} << 29)};
  return rex::test::TranslateSPIRV(words, options);
}

/** Checks that every stored integer is read as its number of 1024ths. */
void CheckReads(const Arithmetic& code, size_t count) {
  const std::vector<u32> unpacked = code.Unpacked();
  REQUIRE(unpacked.size() == count);
  for (const u32 id : unpacked) {
    i32 wrong = 0;
    for (i32 stored = -32768; stored <= 32767; ++stored) {
      const u32 bits = static_cast<u16>(stored) * UINT32_C(0x10001);
      const f32 read = AsFloat(code.Evaluate(id, {bits, bits, bits, bits})[0]);
      wrong += read != static_cast<f32>(stored) / 1024.0f;
    }
    CHECK(wrong == 0);
  }
}

}  // namespace

REX_TEST_CASE("The interlock path stores and reads every 16 bit fixed point number", "[gpu]") {
  using rex::xenos::ColorRenderTargetFormat;
  for (const ColorRenderTargetFormat format :
       {ColorRenderTargetFormat::k_16_16, ColorRenderTargetFormat::k_16_16_16_16}) {
    INFO("format " << std::to_underlying(format));
    const std::vector<u32> words = TranslateInterlock(format);
    const Arithmetic code(words);
    CheckReads(code, format == ColorRenderTargetFormat::k_16_16 ? 2 : 4);

    // One of the two follows a blend.
    const std::vector<std::pair<u32, u32>> packed = code.Packed();
    REQUIRE(packed.size() == 2);
    for (const auto& [stored_id, color_id] : packed) {
      const auto store = [&, stored_id, color_id](f32 color) {
        const u32 bits = AsBits(color);
        return i32{
            static_cast<i16>(code.Evaluate(stored_id, {bits, bits, bits, bits}, color_id)[0])};
      };
      i32 wrong = 0;
      for (i32 stored = -32768; stored <= 32767; ++stored) {
        wrong += store(static_cast<f32>(stored) / 1024.0f) != stored;
      }
      CHECK(wrong == 0);
      CHECK(store(0.0f) == 0);
      CHECK(store(16383.0f / 1024.0f) == 16383);
      CHECK(store(16.0f) == 16384);
      CHECK(store(16385.0f / 1024.0f) == 16385);
      CHECK(store(32767.0f / 1024.0f) == 32767);
      CHECK(store(-1.0f / 1024.0f) == -1);
      CHECK(store(-16.0f) == -16384);
      // Past the range on both sides.
      CHECK(store(32.0f) == 32767);
      CHECK(store(1000.0f) == 32767);
      CHECK(store(std::numeric_limits<f32>::infinity()) == 32767);
      CHECK(store(-32.0f) == -32768);
      CHECK(store(-1000.0f) == -32768);
      CHECK(store(std::numeric_limits<f32>::quiet_NaN()) == 0);
    }
  }
}

REX_TEST_CASE("The resolve shaders read every 16 bit fixed point number", "[gpu]") {
  for (const std::span<const u32> words :
       {std::span<const u32>(kResolveFull8BPPCS), std::span<const u32>(kResolveFull16BPPCS),
        std::span<const u32>(kResolveFull32BPPCS), std::span<const u32>(kResolveFull64BPPCS),
        std::span<const u32>(kResolveFull128BPPCS)}) {
    CheckReads(Arithmetic(words), 1);
  }
}
