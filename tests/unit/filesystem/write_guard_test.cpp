/**
 * @file        tests/unit/filesystem/write_guard_test.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include <memory>
#include <set>
#include <span>
#include <string>
#include <string_view>

#include "rex_test.h"

#include <rex/filesystem/file_system_error.h>

#include "filesystem/fixture.h"

namespace {

using rex::u8;
using rex::filesystem::Access;
using rex::filesystem::Disposition;
using rex::filesystem::MountFlags;
using rex::filesystem::ProviderType;
using rex::filesystem::test::Fixture;
using rex::filesystem::test::ReadText;
using rex::filesystem::test::WriteHost;

class Guard final : public rex::filesystem::IWriteGuard {
 public:
  bool BeforeChange() override {
    ++asked;
    return allow;
  }
  void OnWriteFailed(std::string_view path) override { failed.emplace(path); }
  void OnRemade(std::string_view path) override { failed.erase(std::string(path)); }

  bool allow = true;
  int asked = 0;
  std::set<std::string> failed;
};

class GuardedRoot : public Fixture {
 public:
  GuardedRoot() {
    WriteHost(GetTemp() / "save.bin", "AAAA");
    rex::filesystem::MountEntry entry;
    entry.path = "\\TestRoot";
    entry.type = ProviderType::kHostDirectory;
    entry.source = GetTemp();
    entry.flags = MountFlags::kWritable;
    entry.write_guard = guard;
    REQUIRE(GetFileSystem().Mount(entry));
    REQUIRE(GetFileSystem().Link("test:", "\\TestRoot"));
  }

  std::string OnDisk(std::string_view name) const {
    auto bytes = rex::platform::ReadHostFile(GetTemp() / std::string(name));
    return bytes ? std::string(bytes->begin(), bytes->end()) : std::string("(none)");
  }

  std::shared_ptr<Guard> guard = std::make_shared<Guard>();
};

std::span<const u8> Bytes(std::string_view text) {
  return {reinterpret_cast<const u8*>(text.data()), text.size()};
}

}  // namespace

REX_TEST_CASE_METHOD(GuardedRoot, "A write guard is not asked for reads",
                     "[filesystem][write_guard]") {
  auto reader = Open("test:\\save.bin", {.access = Access::kReadAccess});
  CHECK(ReadText(*reader.file) == "AAAA");
  CHECK(guard->asked == 0);
}

REX_TEST_CASE_METHOD(GuardedRoot, "A write guard that refuses leaves the folder as it was",
                     "[filesystem][write_guard]") {
  guard->allow = false;
  CHECK_FALSE(GetFileSystem().Open("test:\\save.bin", {.disposition = Disposition::kOverwriteIf,
                                                       .access = Access::kReadAccess}));
  CHECK_FALSE(GetFileSystem().Open(
      "test:\\save.bin", {.disposition = Disposition::kOpen, .access = Access::kWriteAccess}));
  CHECK_FALSE(GetFileSystem().Open(
      "test:\\new.bin", {.disposition = Disposition::kCreate, .access = Access::kWriteAccess}));
  CHECK_FALSE(GetFileSystem().Remove("test:\\save.bin"));
  CHECK_FALSE(GetFileSystem().Rename("test:\\save.bin", "test:\\other.bin", false));
  CHECK(OnDisk("save.bin") == "AAAA");
  CHECK(OnDisk("new.bin") == "(none)");
  CHECK(guard->failed.empty());
}

REX_TEST_CASE_METHOD(GuardedRoot, "A guarded file takes writes and knows its size",
                     "[filesystem][write_guard]") {
  auto writer = Open("test:\\save.bin",
                     {.disposition = Disposition::kOverwriteIf, .access = Access::kWriteAccess});
  CHECK(guard->asked >= 1);
  auto written = writer.file->Write(Bytes("BBBBBB"), 0);
  REQUIRE(written);
  CHECK(*written == 6);
  CHECK(writer.file->GetInfo().size == 6);
  REQUIRE(writer.file->SetLength(3));
  CHECK(writer.file->GetInfo().size == 3);
  CHECK(OnDisk("save.bin") == "BBB");
  CHECK(guard->failed.empty());
}

REX_TEST_CASE_METHOD(GuardedRoot, "An open guarded file outlives its mount",
                     "[filesystem][write_guard]") {
  auto writer = Open("test:\\save.bin",
                     {.disposition = Disposition::kOverwriteIf, .access = Access::kWriteAccess});
  REQUIRE(GetFileSystem().Unlink("test:"));
  REQUIRE(GetFileSystem().Unmount("\\TestRoot"));
  CHECK(writer.file->Write(Bytes("CC"), 0));
  writer.file.reset();
  CHECK(OnDisk("save.bin") == "CC");
}
