/**
 * @file        tests/unit/xam/content_save_safety_test.cpp
 *
 * A save that fails must never cost the save that was there.
 *
 * Drives the content manager and the file system the way a title writes a save: every file is
 * opened with CREATE_ALWAYS for reading and then with OPEN_EXISTING for writing, and the package is
 * closed whether that went well or not. All files are made up. The full disk is a file size limit,
 * the refused create a file handle limit. The open, fopen, rename, fsync and fchmod of this program
 * stand in front of those of the C library, for the disks that refuse them.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#if defined(__linux__) && !defined(__ANDROID__)

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <csignal>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <dlfcn.h>
#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include "rex_test.h"

#include <rex/filesystem/file.h>
#include <rex/filesystem/file_open.h>
#include <rex/filesystem/file_system.h>
#include <rex/kernel/title_runtime.h>
#include <rex/kernel/types/content.h>
#include <rex/kernel/types/status.h>
#include <rex/xam/content_manager.h>

#include "kernel/kernel_fixture.h"

static std::atomic<bool> g_two_disks{false};  // refii-pending on one, the saves on the other
static std::atomic<bool> g_no_rights{false};  // a disk that knows no rights
static std::atomic<int> g_failing_fsync{0};   // the n-th from now says the data is lost
static std::atomic<int> g_fsyncs{0};
static std::atomic<int> g_killed_by_rename{
    0};  // the n-th rename from now that works is the last thing done

static std::atomic<bool> g_sidecar_renamed{
    false};  // when somebody comes to read the sidecar's .tmp

static bool GoneMeanwhile(const char* path) {
  const std::string from = path;
  if (!from.ends_with("refii_save.json.tmp") || from.find("refii-pending") != std::string::npos ||
      !g_sidecar_renamed.exchange(false)) {
    return false;
  }
  rename(path, from.substr(0, from.size() - 4).c_str());
  errno = ENOENT;
  return true;
}
extern "C" int open(const char* path, int flags, ...) {
  static auto* real = reinterpret_cast<int (*)(const char*, int, ...)>(dlsym(RTLD_NEXT, "open"));
  va_list rest;
  va_start(rest, flags);
  const mode_t mode = flags & (O_CREAT | O_TMPFILE) ? va_arg(rest, mode_t) : 0;
  va_end(rest);
  return GoneMeanwhile(path) ? -1 : real(path, flags, mode);
}
extern "C" FILE* fopen(const char* path, const char* mode) {
  static auto* real =
      reinterpret_cast<FILE* (*)(const char*, const char*)>(dlsym(RTLD_NEXT, "fopen"));
  return GoneMeanwhile(path) ? nullptr : real(path, mode);
}
extern "C" int rename(const char* from, const char* to) noexcept {
  static auto* real =
      reinterpret_cast<int (*)(const char*, const char*)>(dlsym(RTLD_NEXT, "rename"));
  if (g_two_disks && !strstr(from, "refii-pending") != !strstr(to, "refii-pending")) {
    errno = EXDEV;
    return -1;
  }
  const int result = real(from, to);
  if (result == 0 && g_killed_by_rename > 0 && --g_killed_by_rename == 0) {
    kill(getpid(), SIGKILL);
  }
  return result;
}
extern "C" int fsync(int file) {
  static auto* real = reinterpret_cast<int (*)(int)>(dlsym(RTLD_NEXT, "fsync"));
  ++g_fsyncs;
  if (g_failing_fsync > 0 && --g_failing_fsync == 0) {
    errno = EIO;
    return -1;
  }
  return real(file);
}
extern "C" int fchmod(int file, mode_t mode) noexcept {
  static auto* real = reinterpret_cast<int (*)(int, mode_t)>(dlsym(RTLD_NEXT, "fchmod"));
  if (g_no_rights) {
    errno = EPERM;
    return -1;
  }
  return real(file, mode);
}

namespace {

namespace fs = std::filesystem;
using rex::u8;
using rex::filesystem::Access;
using rex::filesystem::Disposition;
using rex::kernel::ToXResult;
using rex::kernel::X_ERROR_ACCESS_DENIED;
using rex::kernel::XCONTENT_AGGREGATE_DATA;
using rex::kernel::XContentType;
using Files = std::map<std::string, std::string>;

class Limit {
 public:
  Limit(int resource, rlim_t soft) : resource_(resource) {
    signal(SIGXFSZ, SIG_IGN);
    getrlimit(static_cast<__rlimit_resource>(resource_), &before_);
    rlimit now = before_;
    now.rlim_cur = soft;
    setrlimit(static_cast<__rlimit_resource>(resource_), &now);
  }
  ~Limit() { setrlimit(static_cast<__rlimit_resource>(resource_), &before_); }

 private:
  int resource_;
  rlimit before_{};
};

struct ReadOnly {
  explicit ReadOnly(fs::path p) : path(std::move(p)), before(fs::status(path).permissions()) {
    fs::permissions(path, before & ~(fs::perms::owner_write | fs::perms::group_write |
                                     fs::perms::others_write));
  }
  ~ReadOnly() {
    std::error_code ec;
    fs::permissions(path, before, ec);
  }
  fs::path path;
  fs::perms before;
};

Files Save(char letter, size_t main_size = 200000) {
  return {{"mainsave.bin", std::string(main_size, letter)},
          {"herosave.bin", std::string(17408, letter)},
          {"chaptersave.bin", std::string(198, letter)},
          {"checksumsave.bin", std::string(4, letter)}};
}

Files ReadFolder(const fs::path& folder) {
  Files files;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator(folder, ec)) {
    std::ifstream in(entry.path(), std::ios::binary);
    files[entry.path().filename().string()] =
        std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  }
  return files;
}

// Whole saves print as one letter, so that a failure does not print 200000 characters.
std::string Name(const Files& files) {
  for (char letter : {'a', 'b'}) {
    for (size_t size : {size_t(200000), size_t(300000)}) {
      if (files == Save(letter, size)) {
        return std::string(1, letter);
      }
    }
  }
  std::string name = "damaged:";
  for (const auto& [file, text] : files) {
    name +=
        " " + file + "=" + (text.empty() ? "" : text.substr(0, 1)) + std::to_string(text.size());
  }
  return name;
}

constexpr rex::u32 kTitleId = 0x52455831;
constexpr rex::u64 kXUID = 1;

class Console {
 public:
  Console() : root(fixture.GetRoot()), manager(&fixture.GetRuntime().GetContentManager()) {}

  fs::path Title() const { return root / "0000000000000001" / "52455831"; }
  fs::path Package(const std::string& name = "Hero003") const {
    return Title() / "00000001" / name;
  }
  fs::path Pending() const { return Title() / "refii-pending" / "00000001"; }
  Files Left() const {
    Files left;
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(Pending(), ec)) {
      left[entry.path().filename().string()] = "";
    }
    return left;
  }

  static XCONTENT_AGGREGATE_DATA Data(const std::string& name = "Hero003") {
    XCONTENT_AGGREGATE_DATA data{};
    data.device_id = 1;
    data.content_type = XContentType::kSavedGame;
    data.title_id = kTitleId;
    data.SetFileName(name);
    return data;
  }

  void Put(const Files& files, const std::string& name = "Hero003") {
    fs::create_directories(Package(name));
    for (const auto& [file, text] : files) {
      std::ofstream(Package(name) / file, std::ios::binary) << text;
    }
  }

  bool Open(const std::string& name = "Hero003") {
    return manager->OpenContent("save", kXUID, Data(name)).has_value();
  }
  bool Close() { return manager->CloseContent("save").has_value(); }
  bool Create(const std::string& name) {
    return manager->CreateContent("save", kXUID, Data(name)).has_value();
  }

  // A copy as a session that was ended left it, from a build without the whole marker.
  void PutCopy(const Files& files, const std::string& name = "Hero003") {
    fs::create_directories(Pending() / name);
    for (const auto& [file, text] : files) {
      std::ofstream(Pending() / name / file, std::ios::binary) << text;
    }
  }

  std::vector<XCONTENT_AGGREGATE_DATA> List() {
    return manager->ListContent(1, kXUID, XContentType::kSavedGame, kTitleId);
  }
  bool Delete() { return manager->DeleteContent(kXUID, Data()).has_value(); }

  std::unique_ptr<rex::filesystem::IFile> OpenFile(const std::string& file, Disposition how,
                                                   Access access) {
    auto opened = fixture.GetRuntime().GetFileSystem().Open("save:\\" + file,
                                                            {.disposition = how, .access = access});
    return opened ? std::move(opened->file) : nullptr;
  }

  // One file as a title writes it: false as soon as one of its checks would see a failure.
  bool WriteFile(const std::string& file, const std::string& text) {
    const auto reader = OpenFile(file, Disposition::kOverwriteIf, Access::kReadAccess);
    if (!reader) {
      return false;
    }
    const auto writer = OpenFile(file, Disposition::kOpen, Access::kWriteAccess);
    bool written = writer != nullptr;
    for (size_t at = 0; written && at < text.size(); at += 65536) {
      const auto part = std::string_view(text).substr(at, 65536);
      written =
          writer->Write({reinterpret_cast<const u8*>(part.data()), part.size()}, at).has_value();
    }
    return written;
  }

  bool WriteSave(const Files& files) {
    // The small files first here: a failure in the big one leaves the others already replaced.
    for (const auto& [file, text] : files) {
      if (!WriteFile(file, text)) {
        return false;
      }
    }
    return true;
  }

  // What the next session finds: the list, then the open, then the files.
  std::string Load(const std::string& name = "Hero003") {
    const auto list = List();
    if (std::none_of(list.begin(), list.end(),
                     [&](const auto& data) { return data.GetFileName() == name; })) {
      return "not listed";
    }
    if (!Open(name)) {
      return "does not open";
    }
    Close();
    return Name(ReadFolder(Package(name)));
  }

  rex::test::KernelFixture fixture;
  fs::path root;
  rex::xam::IContentManager* manager;
};

// Runs `what` in a child process that is killed right after its n-th rename. False when it got to
// its end.
template <typename What>
bool KilledByRename(int n, What&& what) {
  const pid_t child = fork();
  if (child == 0) {
    g_killed_by_rename = n;
    what();
    _exit(0);
  }
  REQUIRE(child > 0);
  int status = 0;
  waitpid(child, &status, 0);
  return WIFSIGNALED(status);
}

Files Whole(Files files) {
  files[".refii-whole"] = "";
  return files;
}

}  // namespace

REX_TEST_CASE("Save safety: a good save replaces the old one and leaves nothing behind",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  CHECK(c.WriteSave(Save('b', 300000)));
  c.Close();
  CHECK(Name(ReadFolder(c.Package())) == "b");
  CHECK(c.Left().empty());
  CHECK(c.Load() == "b");
}

REX_TEST_CASE("Save safety: a quit can tell that a save is being written", "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  CHECK_FALSE(c.manager->IsWritingContent());
  REQUIRE(c.WriteFile("herosave.bin", "b"));
  CHECK(c.manager->IsWritingContent());
  SECTION("until it is written") {}
  SECTION("until it is put back") {
    Limit full(RLIMIT_FSIZE, 1000);
    CHECK_FALSE(c.WriteFile("mainsave.bin", std::string(2000, 'b')));
  }
  c.Close();
  CHECK_FALSE(c.manager->IsWritingContent());
}

REX_TEST_CASE("Save safety: the disk fills up part-way through a save", "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  {
    Limit full(RLIMIT_FSIZE, 250000);
    CHECK_FALSE(c.WriteSave(Save('b', 300000)));
    c.Close();
  }
  CHECK(Name(ReadFolder(c.Package())) == "a");
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: a full disk the game does not notice", "[xam][save_safety]") {
  // Some titles flush the last block after their last check, so they close as after a success.
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  {
    Limit full(RLIMIT_FSIZE, 299000);
    c.WriteSave(Save('b', 300000));
  }
  c.Close();
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: a write that only half fits is a failed write", "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  {
    Limit full(RLIMIT_FSIZE, 1000 * 256);
    CHECK_FALSE(c.WriteFile("mainsave.bin", std::string(256010, 'b')));
  }
  c.Close();
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: no room for the copy means no change", "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  {
    Limit full(RLIMIT_FSIZE, 100000);
    CHECK_FALSE(c.WriteSave(Save('b')));
    CHECK(Name(ReadFolder(c.Package())) == "a");
    c.Close();
  }
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: a save loads on a full disk", "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  Limit full(RLIMIT_FSIZE, 0);
  REQUIRE(c.Open());
  auto file = c.OpenFile("mainsave.bin", Disposition::kOpen, Access::kReadAccess);
  REQUIRE(file);
  u8 byte = 0;
  CHECK(file->Read({&byte, 1}, 0));
  CHECK(byte == 'a');
  file.reset();
  c.Close();
  CHECK(Name(ReadFolder(c.Package())) == "a");
}

REX_TEST_CASE("Save safety: the old file is deleted and the new one refused",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  REQUIRE(c.WriteFile("herosave.bin", std::string(17408, 'b')));
  {
    Limit handles(RLIMIT_NOFILE, 0);
    CHECK_FALSE(c.WriteFile("mainsave.bin", std::string(200000, 'b')));
  }
  SECTION("and the game gives up") {
    c.Close();
    CHECK(c.Load() == "a");
  }
  SECTION("and the game's second try goes through") {
    CHECK(c.WriteSave(Save('b')));
    c.Close();
    CHECK(c.Load() == "b");
  }
}

REX_TEST_CASE("Save safety: read-only files and folders", "[xam][save_safety]") {
  if (geteuid() == 0) {
    SKIP("root may write anything");
  }
  Console c;
  c.Put(Save('a'));
  SECTION("the whole title folder, as in the play test, but the save's own folder gives way") {
    ReadOnly title(c.Title());
    REQUIRE(c.Open());
    CHECK_FALSE(c.WriteSave(Save('b')));
    c.Close();
    CHECK(Name(ReadFolder(c.Package())) == "a");
  }
  SECTION("the save's folder becomes read-only during the save") {
    REQUIRE(c.Open());
    REQUIRE(c.WriteFile("herosave.bin", std::string(17408, 'b')));
    {
      ReadOnly package(c.Package());
      ReadOnly main(c.Package() / "mainsave.bin");
      CHECK_FALSE(c.WriteFile("mainsave.bin", std::string(200000, 'b')));
      c.Close();
    }
  }
  SECTION("the old save cannot be put back at once: its copy waits") {
    REQUIRE(c.Open());
    {
      Limit full(RLIMIT_FSIZE, 250000);
      CHECK_FALSE(c.WriteSave(Save('b', 300000)));
    }
    ReadOnly type(c.Package().parent_path());
    c.Close();
  }
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: the last session ended between the two renames of a put-back",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  fs::create_directories(c.Pending());
  fs::create_directories(c.Pending() / ".Hero003.replaced");
  fs::rename(c.Package(), c.Pending() / "Hero003");
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: a new save that fails is removed, the others stay",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Create("Hero004"));
  {
    Limit full(RLIMIT_FSIZE, 250000);
    CHECK_FALSE(c.WriteSave(Save('b', 300000)));
  }
  c.Close();
  CHECK_FALSE(fs::exists(c.Package("Hero004")));
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: a copy that may be only half a copy never replaces a good save",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('b'));
  auto half = Save('b');
  SECTION("files are missing") {
    half.erase("mainsave.bin");
    half.erase("herosave.bin");
  }
  SECTION("the last file is cut short") {
    half["mainsave.bin"].resize(65536);
  }
  SECTION("the last file is empty") {
    half["mainsave.bin"].clear();
  }
  SECTION("no file was copied yet") {
    half.clear();
  }
  SECTION("another state, and no sign of which is the good one") {
    half = Save('a');
  }
  c.PutCopy(half);
  CHECK(c.Load() == "b");
  // The copy is kept, for a person to look at: it may be the only good one.
  std::vector<fs::path> kept;
  for (const auto& entry : fs::directory_iterator(c.Pending())) {
    kept.push_back(entry.path());
  }
  if (half.empty()) {
    CHECK(kept.empty());
  } else {
    REQUIRE(kept.size() == 1);
    CHECK(ReadFolder(kept[0]) == half);
  }
  // And it is not in the way of the next save.
  REQUIRE(c.Open());
  CHECK(c.WriteSave(Save('a')));
  c.Close();
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: a whole copy without the marker replaces a torn save, which is kept",
              "[xam][save_safety]") {
  Console c;
  auto torn = Save('b');
  SECTION("a file is cut short") {
    torn["mainsave.bin"].resize(777);
  }
  SECTION("a file is missing") {
    torn.erase("mainsave.bin");
  }
  c.Put(torn);
  c.PutCopy(Save('a'));
  CHECK(c.Load() == "a");
  const auto left = c.Left();
  REQUIRE(left.size() == 1);
  CHECK(ReadFolder(c.Pending() / left.begin()->first) == torn);
}

REX_TEST_CASE("Save safety: a leftover of a deleted save does not block its name",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('b'));
  c.PutCopy(Save('a'), ".Hero003.replaced");
  SECTION("deleted in the game") {
    REQUIRE(c.Delete());
    CHECK(c.Left().empty());
  }
  SECTION("deleted by hand") {
    fs::remove_all(c.Package());
  }
  REQUIRE(c.Create("Hero003"));
  CHECK(c.WriteSave(Save('b')));
  c.Close();
  CHECK(c.Load() == "b");
}

REX_TEST_CASE("Save safety: a disk that refuses rights still takes the copy",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  g_no_rights = true;
  CHECK(c.WriteSave(Save('b')));
  g_no_rights = false;
  c.Close();
  CHECK(c.Load() == "b");
}

REX_TEST_CASE("Save safety: a good save is not told as a refused one", "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  CHECK(c.WriteSave(Save('b')));
  CHECK(c.Close());
  CHECK_FALSE(c.manager->TakeWriteFailure());
}

REX_TEST_CASE("Save safety: the title can tell that a save was refused", "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  SECTION("no copy can be made") {
    std::ofstream(c.Title() / "refii-pending") << "in the way";
    REQUIRE(c.Open());
    CHECK_FALSE(c.WriteSave(Save('b')));
    c.Close();
  }
  SECTION("the disk is full") {
    REQUIRE(c.Open());
    Limit full(RLIMIT_FSIZE, 250000);
    CHECK_FALSE(c.WriteSave(Save('b', 300000)));
    CHECK_FALSE(c.Close());
  }
  SECTION("the last flush fails, after the game's last check") {
    REQUIRE(c.Open());
    CHECK(c.WriteSave(Save('b')));
    g_failing_fsync = 1;
    CHECK_FALSE(c.Close());
    g_failing_fsync = 0;
  }
  SECTION("the copy cannot be taken away, so the next open puts it back") {
    if (geteuid() == 0) {
      SKIP("root may write anything");
    }
    REQUIRE(c.Open());
    CHECK(c.WriteSave(Save('b')));
    ReadOnly copies(c.Pending());
    ReadOnly copy(c.Pending() / "Hero003");
    CHECK_FALSE(c.Close());
  }
  CHECK(c.manager->TakeWriteFailure());
  CHECK_FALSE(c.manager->TakeWriteFailure());
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: the saves are on another disk than the copies", "[xam][save_safety]") {
  Console c;
  auto torn = Save('b');
  torn["mainsave.bin"].resize(777);
  g_two_disks = true;
  SECTION("the last session ended part-way") {
    c.Put(torn);
    c.PutCopy(Save('a'));
  }
  SECTION("a write fails") {
    c.Put(Save('a'));
    REQUIRE(c.Open());
    {
      Limit full(RLIMIT_FSIZE, 250000);
      CHECK_FALSE(c.WriteSave(Save('b', 300000)));
    }
    c.Close();
  }
  SECTION("and the last put-back ended after the torn save was taken away") {
    c.Put(Save('b'), ".Hero003.refii-incoming");
    c.PutCopy(Save('a'));
    fs::create_directories(c.Pending() / ".Hero003.replaced");
  }
  CHECK(c.Load() == "a");
  CHECK(c.Load() == "a");
  CHECK(c.List().size() == 1);
  g_two_disks = false;
}

REX_TEST_CASE("Save safety: the quit flag does not stick", "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  SECTION("the copy is removed from outside during the save") {
    REQUIRE(c.Open());
    CHECK(c.WriteSave(Save('b')));
    fs::remove_all(c.Pending());
    c.Close();
    CHECK(c.Load() == "b");
  }
  SECTION("a new save cannot be made") {
    if (geteuid() == 0) {
      SKIP("root may write anything");
    }
    ReadOnly saves(c.Package().parent_path());
    bool made = true;
    CHECK_NOTHROW(made = c.Create("Hero004"));
    CHECK_FALSE(made);
  }
  CHECK_FALSE(c.manager->IsWritingContent());
}

REX_TEST_CASE("Save safety: a file that goes away while the save is copied", "[xam][save_safety]") {
  // The host's sidecar is written as .tmp and renamed, here between the listing and the copy.
  Console c;
  auto files = Save('a');
  files["refii_save.json.tmp"] = "{}";
  c.Put(files);
  REQUIRE(c.Open());
  g_sidecar_renamed = true;
  CHECK(c.WriteSave(Save('b')));
  CHECK_FALSE(g_sidecar_renamed);
  c.Close();
  const auto now = ReadFolder(c.Package());
  CHECK(now.count("refii_save.json") == 1);
  CHECK(now.at("mainsave.bin") == Save('b')["mainsave.bin"]);
}

REX_TEST_CASE("Save safety: a save does not flush more than it must", "[xam][save_safety]") {
  // Each file and the folder once in the copy, the copy's name; each written file and the folder
  // once in the save; the end of the copy. A file the game did not write is not flushed again.
  Console c;
  auto files = Save('a');
  files["refii_save.json"] = "{}";
  c.Put(files);
  REQUIRE(c.Open());
  g_fsyncs = 0;
  CHECK(c.WriteSave(Save('b')));
  c.Close();
  CHECK(g_fsyncs == (5 + 1 + 1) + (4 + 1) + 1);
}

REX_TEST_CASE("Save safety: a new save the last session did not finish is not listed",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Create("Hero004"));
  REQUIRE(c.WriteFile("herosave.bin", "b"));
  CHECK(c.List().size() == 2);  // this session's own
  c.Close();
  auto half = Save('b');
  half.erase("mainsave.bin");
  c.Put(half, "Hero005");
  c.PutCopy({{".refii-created", ""}}, "Hero005");
  CHECK(c.Load("Hero005") == "not listed");
  CHECK_FALSE(fs::exists(c.Package("Hero005")));
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: the program is killed at any moment of a save", "[xam][save_safety]") {
  // A child process saves and is killed (SIGKILL) a little later each time. The next open must find
  // one whole save: the old one, or the new one if it was finished.
  Console c;
  int64_t whole_us = 0;
  std::map<std::string, int> seen;
  constexpr int kRounds = 150;
  for (int round = 0; round <= kRounds; ++round) {
    fs::remove_all(c.Title());
    c.Put(Save('a'));
    const auto start = std::chrono::steady_clock::now();
    const pid_t child = fork();
    if (child == 0) {
      if (c.Open()) {
        c.WriteSave(Save('b'));
        c.Close();
      }
      _exit(0);
    }
    REQUIRE(child > 0);
    if (round > 0) {
      usleep(static_cast<useconds_t>(whole_us * round / kRounds));
      kill(child, SIGKILL);
    }
    int status = 0;
    waitpid(child, &status, 0);
    if (round == 0) {
      whole_us = std::chrono::duration_cast<std::chrono::microseconds>(
                     std::chrono::steady_clock::now() - start)
                     .count();
    }
    const auto found = c.Load();
    ++seen[found];
    if (found != "a" && found != "b") {
      UNSCOPED_INFO("killed after " << whole_us * round / kRounds << " us: " << found);
    }
  }
  for (const auto& [found, times] : seen) {
    UNSCOPED_INFO(times << " x " << found);
  }
  CHECK(seen["a"] + seen["b"] == kRounds + 1);
}

REX_TEST_CASE("Save safety: a delete the last session did not finish is finished",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  auto rest = Save('b');
  rest.erase("mainsave.bin");
  c.PutCopy(rest, ".Hero004.done");
  CHECK(c.Load("Hero004") == "not listed");
  CHECK(c.Left().empty());
  CHECK(c.Load() == "a");
}

REX_TEST_CASE("Save safety: a deleted save takes its copy along", "[xam][save_safety]") {
  Console c;
  c.Put(Save('b'));
  c.PutCopy(Save('a'));
  SECTION("by one rename") {}
  SECTION("in place, the saves being on another disk") {
    g_two_disks = true;
  }
  const bool deleted = c.Delete();
  g_two_disks = false;
  CHECK(deleted);
  CHECK(c.Load() == "not listed");
  CHECK(c.Left().empty());
}

REX_TEST_CASE("Save safety: the program is killed at any moment of a delete",
              "[xam][save_safety]") {
  // As above, for a hero the player deletes: the next session finds the whole save or none.
  Console c;
  int64_t whole_us = 0;
  std::map<std::string, int> seen;
  constexpr int kRounds = 150;
  for (int round = 0; round <= kRounds; ++round) {
    fs::remove_all(c.Title());
    c.Put(Save('a'));
    const auto start = std::chrono::steady_clock::now();
    const pid_t child = fork();
    if (child == 0) {
      (void)c.Delete();
      _exit(0);
    }
    REQUIRE(child > 0);
    if (round > 0) {
      usleep(static_cast<useconds_t>(whole_us * round / kRounds));
      kill(child, SIGKILL);
    }
    int status = 0;
    waitpid(child, &status, 0);
    if (round == 0) {
      whole_us = std::chrono::duration_cast<std::chrono::microseconds>(
                     std::chrono::steady_clock::now() - start)
                     .count();
    }
    ++seen[c.Load()];
    CHECK(c.Left().empty());
  }
  for (const auto& [found, times] : seen) {
    UNSCOPED_INFO(times << " x " << found);
  }
  CHECK(seen["a"] + seen["not listed"] == kRounds + 1);
}

REX_TEST_CASE("Save safety: a deleted save does not come back from its copies",
              "[xam][save_safety]") {
  // Killed after each rename of the delete, and again after each rename of the listing after it.
  // The first rename takes the package away: from there on the hero is deleted.
  bool replaced = false, copy = false;
  SECTION("a replaced state and a copy") {
    replaced = copy = true;
  }
  SECTION("a replaced state") {
    replaced = true;
  }
  SECTION("a copy") {
    copy = true;
  }
  Console c;
  const auto list = [&] { (void)c.List(); };
  int kills = 0;
  bool delete_killed = true;
  for (int first = 1; delete_killed; ++first) {
    bool list_killed = true;
    for (int second = 1; list_killed; ++second) {
      fs::remove_all(c.Title());
      c.Put(Save('b'));
      if (copy) {
        c.PutCopy(Whole(Save('a')));
      }
      if (replaced) {
        c.PutCopy(Save('b'), ".Hero003.replaced");
      }
      delete_killed = KilledByRename(first, [&] { (void)c.Delete(); });
      kills += delete_killed;
      list_killed = KilledByRename(second, list);
      INFO("delete killed after rename " << first << ", listing after rename " << second);
      CHECK(c.Load() == "not listed");
      CHECK(c.Left().empty());
    }
  }
  CHECK(kills > 0);
}

REX_TEST_CASE("Save safety: a new save after an unfinished delete, without a listing",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('b'));
  c.PutCopy(Whole(Save('a')));
  c.PutCopy(Save('b'), ".Hero003.replaced");
  REQUIRE(KilledByRename(1, [&] { (void)c.Delete(); }));
  REQUIRE_FALSE(fs::exists(c.Package()));
  REQUIRE(fs::exists(c.Pending() / "Hero003"));
  REQUIRE(c.Create("Hero003"));
  CHECK(c.WriteSave(Save('b', 300000)));
  CHECK(c.Close());
  CHECK(c.Load() == "b");
  CHECK(ReadFolder(c.Package()) == Save('b', 300000));
  CHECK(c.Left().empty());
}

REX_TEST_CASE("Save safety: a new save of a deleted one's name keeps its own copy",
              "[xam][save_safety]") {
  Console c;
  c.PutCopy(Save('b', 300000), ".Hero003.done");
  auto torn = Save('b');
  torn.erase("mainsave.bin");
  c.PutCopy(Whole(Save('a')));
  SECTION("the new save is there, part-written") {
    c.Put(torn);
  }
  SECTION("its put-back was cut short") {
    fs::create_directories(c.Package().parent_path());
    c.PutCopy(torn, ".Hero003.replaced");
  }
  CHECK(c.Load() == "a");
  CHECK(c.Left().empty());
}

REX_TEST_CASE("Save safety: a copy stays while its save is out of reach", "[xam][save_safety]") {
  Console c;
  c.PutCopy(Save('b'), ".Hero003.done");
  c.PutCopy(Whole(Save('a')));
  fs::create_directory_symlink(c.root / "not there", c.Package().parent_path());
  CHECK(c.Load() == "not listed");
  CHECK(ReadFolder(c.Pending() / "Hero003") == Whole(Save('a')));
}

REX_TEST_CASE("Save safety: a deleted save that cannot be removed does not block its name",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  fs::create_directories(c.Package() / "sub");
  std::ofstream(c.Package() / "sub" / "file") << "x";
  fs::permissions(c.Package() / "sub", fs::perms::owner_read | fs::perms::owner_exec);
  CHECK(c.Delete());
  CHECK(c.Load() == "not listed");
  for (char letter : {'b', 'a', 'b'}) {
    REQUIRE((fs::exists(c.Package()) ? c.Open() : c.Create("Hero003")));
    CHECK(c.WriteSave(Save(letter)));
    CHECK(c.Close());
    CHECK(c.Load() == std::string(1, letter));
  }
  CHECK(c.Delete());
  CHECK(c.Load() == "not listed");
  for (const auto& entry : fs::recursive_directory_iterator(c.Pending())) {
    if (entry.path().filename() == "sub") {
      fs::permissions(entry.path(), fs::perms::owner_all);  // so that the test can clean up
    }
  }
}

REX_TEST_CASE("Save safety: a refused delete changes nothing", "[xam][save_safety]") {
  Console c;
  c.Put(Save('b'));
  c.PutCopy(Whole(Save('a')));
  SECTION("the saves are read only") {
    ReadOnly saves(c.Package().parent_path());
    CHECK(ToXResult(c.manager->DeleteContent(kXUID, Console::Data())) == X_ERROR_ACCESS_DENIED);
  }
  SECTION("the folder of the copies is read only") {
    ReadOnly copies(c.Pending());
    CHECK(ToXResult(c.manager->DeleteContent(kXUID, Console::Data())) == X_ERROR_ACCESS_DENIED);
  }
  CHECK(ReadFolder(c.Package()) == Save('b'));
  CHECK(ReadFolder(c.Pending() / "Hero003") == Whole(Save('a')));
  CHECK(c.Delete());
  CHECK(c.Load() == "not listed");
  CHECK(c.Left().empty());
}

REX_TEST_CASE("Save safety: a close leaves the files the title still holds open",
              "[xam][save_safety]") {
  // The handle belongs to the title. Closed for it, its number goes to the next object, and the
  // late close of the title then hits that one.
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  auto held = c.OpenFile("mainsave.bin", Disposition::kOpen, Access::kReadAccess);
  REQUIRE(held);
  CHECK(c.WriteFile("herosave.bin", "b"));
  CHECK(c.Close());
  u8 byte = 0;
  CHECK(held->Read({&byte, 1}, 0));
  CHECK(byte == 'a');
  held.reset();
  CHECK(c.Open());
  CHECK(c.Close());
}

REX_TEST_CASE("Save safety: a file held past the close changes nothing any more",
              "[xam][save_safety]") {
  Console c;
  c.Put(Save('a'));
  REQUIRE(c.Open());
  auto held = c.OpenFile("mainsave.bin", Disposition::kOpen, Access::kWriteAccess);
  REQUIRE(held);
  CHECK(c.Close());
  const u8 byte = 'b';
  CHECK_FALSE(held->Write({&byte, 1}, 0));
  CHECK(Name(ReadFolder(c.Package())) == "a");
}

#endif  // Linux
