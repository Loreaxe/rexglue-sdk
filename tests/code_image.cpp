#include "code_image.h"

#include "object_app.h"
#include "rex_test.h"
#include "temp_folder.h"
#include "codegen/tool_runtime.h"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iterator>

#include "codegen/manifest.h"
#include "codegen/project_recompiler.h"
#include <rex/filesystem/xex.h>
#include <rex/logging/logger.h>

#include "base/xex_builder.h"
#include "filesystem/pe_format.h"
#include "rexglue/log_categories.h"
#include "test_memory.h"

namespace rex::test {

std::vector<u8> BuildCodeImage(std::span<const u32> words, std::span<const PDataEntry> pdata,
                               std::span<const u32> rdata, u32 base) {
  std::vector<u8> image(kCodeImageSize, 0);
  namespace pe = rex::filesystem::pe;
  auto* dos = reinterpret_cast<pe::DOSHeader*>(image.data());
  dos->magic = pe::kDOSMagic;
  dos->last_page_size = 0x90;
  dos->pe_offset = 0x80;
  auto* nt = reinterpret_cast<pe::PEHeaders*>(image.data() + 0x80);
  nt->signature = pe::kPESignature;
  nt->file.machine = pe::kMachinePowerPCBE;
  nt->file.section_count = rdata.empty() ? 2 : 3;
  nt->file.optional_header_size = sizeof(pe::OptionalHeader32);
  nt->file.flags = pe::kFileIs32Bit;
  nt->optional.magic = pe::kOptionalHeader32Magic;
  nt->optional.subsystem = pe::kSubsystemXbox;
  nt->optional.image_base = base;
  nt->optional.headers_size = kCodeImageCodeOffset;
  nt->optional.directories[pe::kExceptionDirectory].rva = kCodeImagePDataOffset;
  nt->optional.directories[pe::kExceptionDirectory].size = static_cast<u32>(pdata.size() * 8);
  auto* section = reinterpret_cast<pe::SectionHeader*>(image.data() + 0x80 + sizeof(pe::PEHeaders));
  std::memcpy(section->name.data(), ".text", 5);
  section->rva = kCodeImageCodeOffset;
  section->virtual_size = std::max<u32>(0x200, static_cast<u32>(words.size() * 4));
  section->flags = rex::filesystem::kPESectionMemoryExecute;
  auto* pdata_section = section + 1;
  std::memcpy(pdata_section->name.data(), ".pdata", 6);
  pdata_section->rva = kCodeImagePDataOffset;
  pdata_section->virtual_size = 0x100;
  if (!rdata.empty()) {
    auto* rdata_section = pdata_section + 1;
    std::memcpy(rdata_section->name.data(), ".rdata", 6);
    rdata_section->rva = kCodeImageRDataOffset;
    rdata_section->virtual_size = std::max<u32>(0x100, static_cast<u32>(rdata.size() * 4));
    u32 rdata_offset = kCodeImageRDataOffset;
    for (u32 word : rdata) {
      PutBE32(image, rdata_offset, word);
      rdata_offset += 4;
    }
  }
  u32 offset = kCodeImagePDataOffset;
  for (const auto& entry : pdata) {
    PutBE32(image, offset, entry.begin);
    PutBE32(image, offset + 4, entry.prolog | (entry.length << 8) | entry.flags);
    offset += 8;
  }
  offset = kCodeImageCodeOffset;
  for (u32 word : words) {
    PutBE32(image, offset, word);
    offset += 4;
  }
  return image;
}

std::string ReadGeneratedTree(const std::filesystem::path& root) {
  std::string text;
  for (const auto& entry : std::filesystem::recursive_directory_iterator(root)) {
    if (!entry.is_regular_file()) {
      continue;
    }
    std::ifstream in(entry.path(), std::ios::binary);
    text.append(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  return text;
}

Result<void> GenerateFromImage(const TempFolder& folder, std::vector<u8> image,
                               std::string_view extra_manifest, bool force) {
  return GenerateFromImage(folder, std::move(image), extra_manifest, force, {}, nullptr, {});
}

Result<void> GenerateFromImage(const TempFolder& folder, std::vector<u8> image,
                               std::string_view extra_manifest, bool force,
                               std::vector<XEXImportSpec> imports, log::ILogSink* sink,
                               std::string_view project_keys) {
  XEXSpec spec;
  spec.load_address = kCodeImageBase;
  spec.entry_point = kCodeImageBase + kCodeImageCodeOffset;
  spec.page_size_4kb = false;
  spec.image = std::move(image);
  spec.imports = std::move(imports);
  const auto file = BuildXEX(spec);
  std::ofstream(folder.path / "entry.xex", std::ios::binary)
      .write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
  const auto manifest_path = folder.path / "demo_manifest.toml";
  std::ofstream(manifest_path) << "[project]\nname = \"demo\"\n"
                               << project_keys << R"(
[entrypoint]
file_path = "entry.xex"
out_directory_path = "generated/entry"
)" << extra_manifest;
  const auto manifest = codegen::ManifestConfig::Load(manifest_path);
  if (!manifest) {
    return Err<void>(ErrorCategory::kConfig, "the manifest did not load");
  }

  test::ReleaseTestMemory();
  Logger& logger = REX_LOGGER();
  REQUIRE(logger.debugger.Set(false));
  ScopeGuard sink_guard;
  if (sink) {
    sink_guard = logger.AddSink(*sink);
  }
  REQUIRE(logger.AddCategories(rexglue::kLogCategories));
  codegen::ProjectRecompiler recompiler(*manifest);
  test::TempFolder tool_root("rex_recompiler_tool_");
  test::ObjectApp<codegen::ToolApp> tools("recompiler_test", tool_root.path);
  codegen::ProjectRecompilerOptions options;
  options.tools = &tools;
  options.force = force;
  options.depfile = folder.path / "generated" / "entry" / "codegen.d";
  auto result = recompiler.Run(options);
  logger.RemoveCategories(rexglue::kLogCategories);
  if (sink) {
    sink_guard.Reset();
  }
  return result;
}

}  // namespace rex::test
