/**
 * @file        tests/unit/xam/content_layout_test.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include <chrono>
#include <filesystem>
#include <format>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "rex_test.h"

#include <rex/filesystem/file_system.h>
#include <rex/filesystem/mount.h>
#include <rex/kernel/title_runtime.h>
#include <rex/kernel/types/content.h>
#include <rex/kernel/types/status.h>
#include <rex/xam/user_profile.h>

#include "file_text.h"
#include "kernel/kernel_fixture.h"
#include "kernel/test_access.h"
#include "kernel/title_state.h"
#include "kernel/title_image.h"
#include "xam/content_manager.h"
#include "xam/xam_state.h"
#include "base/xex_builder.h"

namespace {

namespace fs = std::filesystem;
using rex::u32;
using rex::u64;
using rex::filesystem::Access;
using rex::filesystem::Disposition;
using rex::kernel::ToXResult;
using rex::kernel::X_ERROR_ACCESS_DENIED;
using rex::kernel::XCONTENT_AGGREGATE_DATA;
using rex::kernel::XContentType;
using rex::test::Caller;
using rex::test::WriteText;

constexpr u64 kXUID = 0xE000000000000001;
constexpr u32 kOtherTitle = 0x4F544852;
constexpr u32 kHDD = 1;

rex::test::XEXSpec Executable() {
  rex::test::XEXSpec spec;
  spec.load_address = rex::test::kTitleImageBase;
  spec.entry_point = rex::test::kTitleEntry;
  spec.image = rex::test::BuildTitleImage();
  return spec;
}

/** A runtime with a running title, so that content can belong to another one. */
class RunningTitle {
 public:
  RunningTitle()
      : fixture([](const fs::path& root) {
          fs::create_directories(root / "scratch");
          const auto file = rex::test::BuildXEX(Executable());
          std::ofstream(root / "scratch" / "default.xex", std::ios::binary)
              .write(reinterpret_cast<const char*>(file.data()),
                     static_cast<std::streamsize>(file.size()));
        }) {
    auto& runtime = fixture.GetRuntime();
    rex::filesystem::MountEntry entry;
    entry.path = "\\Device\\Scratch";
    entry.type = rex::filesystem::ProviderType::kHostDirectory;
    entry.source = fixture.GetRoot() / "scratch";
    REQUIRE(runtime.GetFileSystem().Mount(entry));
    REQUIRE(runtime.GetFileSystem().Link("scratch:", "\\Device\\Scratch"));
    REQUIRE(StateOf(runtime).LoadXEXImage("scratch:\\default.xex"));
  }

  rex::xam::ContentLayout Layout() const {
    return {.single_profile = true,
            .title_folders = std::format("{:08X}=First Game;{:08X}=Second Game;nonsense;"
                                         "12345678=../out;12345679=",
                                         title, kOtherTitle),
            .dlc_root = {}};
  }

  std::unique_ptr<rex::xam::ContentManager> Manager(const rex::xam::ContentLayout& layout) const {
    auto& xam = rex::xam::CurrentXAM();
    return std::make_unique<rex::xam::ContentManager>(xam.GetTitle(), xam.GetUserProfile(), layout);
  }

  static XCONTENT_AGGREGATE_DATA Data(const std::string& name, u32 title_id,
                                      XContentType type = XContentType::kSavedGame) {
    XCONTENT_AGGREGATE_DATA data{};
    data.device_id = kHDD;
    data.content_type = type;
    data.title_id = title_id;
    data.SetFileName(name);
    return data;
  }

  rex::test::KernelFixture fixture;
  u32 title = Executable().title_id;
};

using Listing = std::vector<std::string>;

Listing Names(const std::vector<XCONTENT_AGGREGATE_DATA>& listed) {
  Listing names;
  for (const auto& data : listed) {
    names.push_back(data.GetFileName());
  }
  return names;
}

void PutPackage(const fs::path& folder, std::chrono::hours age = {}) {
  fs::create_directories(folder);
  WriteText(folder / "save.bin", "a");
  fs::last_write_time(folder, fs::file_time_type::clock::now() - age);
}

}  // namespace

REX_TEST_CASE("Content layout: with one profile per root the title folders have their names",
              "[xam][content][layout]") {
  RunningTitle t;
  const fs::path root = t.fixture.GetRoot();
  const auto manager = t.Manager(t.Layout());
  const auto save = RunningTitle::Data("Hero", rex::kernel::kRunningTitleID);
  REQUIRE(manager->CreateContent("save", kXUID, save));
  REQUIRE(manager->WriteContentHeaderFile(kXUID, save));
  CHECK(manager->CloseContent("save"));
  CHECK(fs::is_directory(root / "First Game" / "00000001" / "Hero"));
  CHECK(fs::is_regular_file(root / "First Game" / "Headers" / "00000001" / "Hero.header"));
  CHECK(manager->ResolveGameUserContentPath() == root / "First Game" / "profile");
  // The XUID picks no folder, so a package is found under any.
  CHECK(manager->HasContent(kXUID + 1, save));
  // A folder name that leaves the root is not used.
  PutPackage(root / "12345678" / "00000001" / "Plain");
  CHECK(Names(manager->ListContent(kHDD, kXUID, XContentType::kSavedGame, 0x12345678)) ==
        Listing{"Plain"});
}

REX_TEST_CASE("Content layout: with one profile per root a package is listed for one owner",
              "[xam][content][layout]") {
  RunningTitle t;
  const auto manager = t.Manager(t.Layout());
  PutPackage(t.fixture.GetRoot() / "First Game" / "00000001" / "Hero");
  PutPackage(t.fixture.GetRoot() / "First Game" / "00000002" / "Island");
  const auto list = [&](u64 xuid, XContentType type) {
    return Names(manager->ListContent(kHDD, xuid, type));
  };
  CHECK(list(kXUID, XContentType::kSavedGame) == Listing{"Hero"});
  CHECK(list(0, XContentType::kSavedGame).empty());
  CHECK(list(kXUID, XContentType::kMarketplaceContent).empty());
  CHECK(list(0, XContentType::kMarketplaceContent) == Listing{"Island"});
}

REX_TEST_CASE("Content layout: the last changed package is listed first",
              "[xam][content][layout]") {
  RunningTitle t;
  const auto manager = t.Manager(t.Layout());
  const fs::path saves = t.fixture.GetRoot() / "First Game" / "00000001";
  PutPackage(saves / "Hero001", std::chrono::hours(2));
  PutPackage(saves / "Hero002", std::chrono::hours(1));
  PutPackage(saves / "Hero003", std::chrono::hours(3));
  const auto list = [&] {
    return Names(manager->ListContent(kHDD, kXUID, XContentType::kSavedGame));
  };
  CHECK(list() == Listing{"Hero002", "Hero001", "Hero003"});

  manager->SetListingFilter(
      [](const fs::path& package) { return package.filename() == "Hero002"; });
  CHECK(list() == Listing{"Hero001", "Hero003"});
  manager->SetListingFilter({});
  CHECK(list().size() == 3);
}

REX_TEST_CASE("Content layout: the content of another title is opened to read it only",
              "[xam][content][layout]") {
  RunningTitle t;
  const auto manager = t.Manager(t.Layout());
  const fs::path package = t.fixture.GetRoot() / "Second Game" / "00000001" / "Hero";
  PutPackage(package);
  CHECK(Names(manager->ListContent(kHDD, kXUID, XContentType::kSavedGame, kOtherTitle)) ==
        Listing{"Hero"});
  const auto data = RunningTitle::Data("Hero", kOtherTitle);
  REQUIRE(manager->OpenContent("other", kXUID, data));
  auto& files = t.fixture.GetRuntime().GetFileSystem();
  CHECK(files.Open("other:\\save.bin",
                   {.disposition = Disposition::kOpen, .access = Access::kReadAccess}));
  CHECK_FALSE(files.Open("other:\\new.bin",
                         {.disposition = Disposition::kCreate, .access = Access::kWriteAccess}));
  CHECK_FALSE(files.Remove("other:\\save.bin"));
  CHECK(manager->CloseContent("other"));
  CHECK(fs::is_regular_file(package / "save.bin"));
  CHECK_FALSE(fs::exists(package / "new.bin"));
  CHECK_FALSE(fs::exists(t.fixture.GetRoot() / "Second Game" / "refii-pending"));
}

REX_TEST_CASE("Content layout: a title cannot change the content of another title",
              "[xam][content][layout]") {
  RunningTitle t;
  t.fixture.RunOnGuestThread([&](Caller& c) {
    auto& manager = c.GetRuntime().GetContentManager();
    const u64 xuid = rex::xam::CurrentXAM().GetUserProfile().GetXUID();
    // The host may, as an installer does.
    const auto theirs = RunningTitle::Data("Hero", kOtherTitle);
    REQUIRE(manager.CreateContent("host", xuid, theirs));
    REQUIRE(manager.CloseContent("host"));

    const u32 data = c.Alloc(sizeof(XCONTENT_AGGREGATE_DATA));
    auto* guest =
        StateOf(c.GetRuntime()).GetAddressSpace()->TranslateVirtual<XCONTENT_AGGREGATE_DATA*>(data);
    *guest = theirs;
    const u32 root = c.AllocString("save");
    constexpr u32 kCreateNew = 1;
    constexpr u32 kCreateAlways = 2;
    constexpr u32 kOpenExisting = 3;
    constexpr u32 kOpenAlways = 4;
    constexpr u32 kTruncateExisting = 5;
    for (const u32 disposition : {kCreateAlways, kTruncateExisting}) {
      CHECK(c.XAM("XamContentCreateInternal", {root, data, disposition, 0, 0, 0, 0, 0}) ==
            X_ERROR_ACCESS_DENIED);
    }
    CHECK(c.XAM("XamContentDeleteInternal", {data, 0}) == X_ERROR_ACCESS_DENIED);
    CHECK(manager.HasContent(xuid, theirs));
    for (const u32 disposition : {kOpenExisting, kOpenAlways}) {
      CHECK(c.XAM("XamContentCreateInternal", {root, data, disposition, 0, 0, 0, 0, 0}) == 0);
      CHECK(manager.CloseContent("save"));
    }

    const auto missing = RunningTitle::Data("New", kOtherTitle);
    *guest = missing;
    for (const u32 disposition : {kCreateNew, kCreateAlways, kOpenAlways}) {
      CHECK(c.XAM("XamContentCreateInternal", {root, data, disposition, 0, 0, 0, 0, 0}) ==
            X_ERROR_ACCESS_DENIED);
    }
    CHECK_FALSE(manager.HasContent(xuid, missing));
  });
}

REX_TEST_CASE("Content layout: the folder of downloaded content is only read",
              "[xam][content][layout]") {
  RunningTitle t;
  const fs::path dlc = t.fixture.GetRoot() / "dlc";
  PutPackage(dlc / "Island");
  PutPackage(dlc / "Headers");
  PutPackage(dlc / ".hidden");
  auto layout = t.Layout();
  layout.dlc_root = dlc;
  const auto manager = t.Manager(layout);
  constexpr XContentType kType = XContentType::kMarketplaceContent;
  CHECK(Names(manager->ListContent(kHDD, 0, kType)) == Listing{"Island"});
  // Another title has its own.
  CHECK(manager->ListContent(kHDD, 0, kType, kOtherTitle).empty());

  const auto island = RunningTitle::Data("Island", rex::kernel::kRunningTitleID, kType);
  const auto license = manager->OpenContent("dlc", 0, island);
  REQUIRE(license);
  CHECK(*license == 0xFFFFFFFF);
  auto& files = t.fixture.GetRuntime().GetFileSystem();
  CHECK_FALSE(files.Open("dlc:\\new.bin",
                         {.disposition = Disposition::kCreate, .access = Access::kWriteAccess}));
  CHECK(manager->CloseContent("dlc"));
  CHECK(ToXResult(manager->DeleteContent(0, island)) == X_ERROR_ACCESS_DENIED);
  CHECK(ToXResult(manager->SetContentThumbnail(0, island, {1})) == X_ERROR_ACCESS_DENIED);
  const auto other = RunningTitle::Data("Other", rex::kernel::kRunningTitleID, kType);
  CHECK(ToXResult(manager->CreateContent("dlc", 0, other)) == X_ERROR_ACCESS_DENIED);
  CHECK(fs::is_regular_file(dlc / "Island" / "save.bin"));
  CHECK_FALSE(fs::exists(dlc / "Other"));
}
