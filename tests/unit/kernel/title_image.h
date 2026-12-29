/**
 * @file        tests/unit/kernel/title_image.h
 * @brief       A minimal title on disk and the recompiled image with its code and image ranges
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <array>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <vector>

#include <rex/kernel/recompiled_module.h>
#include <rex/kernel/title_runtime.h>
#include <rex/ppc/image.h>
#include <rex/filesystem/xex.h>

#include "base/xex_builder.h"
#include "rex_test.h"
#include "filesystem/pe_format.h"

namespace rex::test {

constexpr u32 kTitleImageBase = 0x82000000;
constexpr u32 kTitleEntry = 0x82001000;
constexpr u32 kTitleId = 0x4D5307E6;

inline std::vector<u8> BuildTitleImage() {
  std::vector<u8> image(0x2000, 0);
  namespace pe = rex::filesystem::pe;
  auto* dos = reinterpret_cast<pe::DOSHeader*>(image.data());
  dos->magic = pe::kDOSMagic;
  dos->last_page_size = 0x90;
  dos->pe_offset = 0x80;
  auto* nt = reinterpret_cast<pe::PEHeaders*>(image.data() + 0x80);
  nt->signature = pe::kPESignature;
  nt->file.machine = pe::kMachinePowerPCBE;
  nt->file.section_count = 1;
  nt->file.optional_header_size = sizeof(pe::OptionalHeader32);
  nt->file.flags = pe::kFileIs32Bit;
  nt->optional.magic = pe::kOptionalHeader32Magic;
  nt->optional.subsystem = pe::kSubsystemXbox;
  nt->optional.headers_size = 0x1000;
  auto* section = reinterpret_cast<pe::SectionHeader*>(image.data() + 0x80 + sizeof(pe::PEHeaders));
  std::memcpy(section->name.data(), ".text", 5);
  section->rva = 0x1000;
  section->virtual_size = 0x1000;
  section->flags = rex::filesystem::kPESectionMemoryExecute;
  return image;
}

inline void WriteTitle(const std::filesystem::path& game_root,
                       const std::array<u8, 0x14>& section_digest = {}) {
  XEXSpec spec;
  spec.load_address = kTitleImageBase;
  spec.entry_point = kTitleEntry;
  spec.title_id = kTitleId;
  spec.image = BuildTitleImage();
  spec.section_digest = section_digest;
  const auto file = BuildXEX(spec);
  std::filesystem::create_directories(game_root);
  std::ofstream(game_root / "default.xex", std::ios::binary)
      .write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
}

inline ppc::PPCImage MakeTitleImage(const PPCFuncMapping* mappings = nullptr,
                                    const std::array<u8, 0x14>& section_digest = {}) {
  ppc::PPCImage image{};
  image.code_base = kTitleEntry;
  image.code_size = 0x1000;
  image.image_base = kTitleImageBase;
  image.image_size = 0x10000;
  image.func_mappings = mappings;
  image.section_digest = section_digest;
  return image;
}

/**
 * Sets the selector of a runtime to code.
 *
 * @param title The runtime.
 * @param code The module, which must outlive the runtime.
 */
inline void UseImage(kernel::TitleRuntime& title, kernel::RecompiledModule& code) {
  REQUIRE(title.SetImageSelector(
      [&code](const kernel::ImageQuery&) -> Result<kernel::IRecompiledImage*> {
        return static_cast<kernel::IRecompiledImage*>(&code);
      }));
}

/** Holds a module over an image, as a base class that builds before the app that takes it. */
class CodeHolder {
 public:
  explicit CodeHolder(const ppc::PPCImage& image) : code_("test_code", image) {}

  kernel::RecompiledModule& GetCode() { return code_; }

 private:
  kernel::RecompiledModule code_;
};

}  // namespace rex::test
