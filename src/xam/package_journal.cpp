/**
 * @file        xam/package_journal.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "xam/package_journal.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <format>
#include <fstream>
#include <future>
#include <iterator>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <rex/platform.h>
#if REX_PLATFORM_WIN32
#include <io.h>
#include <share.h>
#else
#include <unistd.h>
#endif

#include <rex/logging/log_category.h>
#include <rex/string/text.h>

namespace rex::xam {

namespace {

constexpr const char* kPendingDirName = "refii-pending";
constexpr const char* kCreatedMarkerName = ".refii-created";
constexpr const char* kDoneMarkerName = ".refii-done";
constexpr const char* kWholeMarkerName = ".refii-whole";
constexpr std::string_view kIncomingSuffix = ".refii-incoming";
constexpr const char* kLeftOpen = "the last session ended part-way through writing it";

FILE* OpenStream(const std::filesystem::path& path, const char* mode) {
#if REX_PLATFORM_WIN32
  const std::wstring wide(mode, mode + std::char_traits<char>::length(mode));
  return _wfsopen(path.c_str(), wide.c_str(), _SH_DENYNO);
#else
  return fopen(path.c_str(), mode);
#endif
}

std::filesystem::path PendingPath(const std::filesystem::path& package_path) {
  const auto type_dir = package_path.parent_path();
  return type_dir.parent_path() / kPendingDirName / type_dir.filename() / package_path.filename();
}

std::filesystem::path PendingSibling(const std::filesystem::path& pending,
                                     std::string_view suffix) {
  return pending.parent_path() /
         rex::string::to_path("." + rex::string::PathToUTF8(pending.filename()) +
                              std::string(suffix));
}

// One thread at a time moves packages and copies around. Nothing below takes another lock.
std::recursive_mutex g_pending_mutex;

// A disk that cannot flush at all says so in other words (EINVAL): that is no lost write.
bool FlushLostData() {
#if REX_PLATFORM_WIN32
  return errno == EIO || errno == ENOSPC;
#else
  return errno == EIO || errno == ENOSPC || errno == EDQUOT;
#endif
}

// Puts what was written to `path` on the disk. False only when the disk refused data it had
// accepted before; a file that cannot be opened for this has none of ours waiting, unless `ours`.
bool SyncPath(const std::filesystem::path& path, bool ours = false) {
#if REX_PLATFORM_WIN32
  int file = -1;
  // A folder does not open: nothing to do.
  if (_wsopen_s(&file, path.c_str(), _O_RDWR | _O_BINARY, _SH_DENYNO, 0) != 0) {
    return !ours;
  }
  const bool synced = _commit(file) == 0 || !FlushLostData();
  _close(file);
#else
  const int file = open(path.c_str(), O_RDONLY | O_CLOEXEC);
  if (file < 0) {
    return !ours;
  }
  const bool synced = fsync(file) == 0 || !FlushLostData();
  close(file);
#endif
  return synced;
}

// Several files at once: a journal takes them in one turn of the disk, and a game thread waits for
// this.
bool SyncFiles(const std::vector<std::filesystem::path>& files, bool ours) {
  std::vector<std::future<bool>> others;
  for (size_t i = 1; i < files.size(); ++i) {
    others.push_back(std::async(std::launch::async | std::launch::deferred,
                                [&files, i, ours] { return SyncPath(files[i], ours); }));
  }
  bool synced = files.empty() || SyncPath(files.front(), ours);
  for (auto& other : others) {
    synced = other.get() && synced;
  }
  return synced;
}

// A rename the host may refuse for a moment (Windows: a virus scanner or cloud sync holds a file).
bool RenamePatiently(const std::filesystem::path& from, const std::filesystem::path& to,
                     std::error_code& ec) {
  for (int attempt = 0;; ++attempt) {
    std::filesystem::rename(from, to, ec);
    if (!ec) {
      return true;
    }
    if (!REX_PLATFORM_WIN32 || attempt == 10 || ec == std::errc::cross_device_link) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

bool RenamePatiently(const std::filesystem::path& from, const std::filesystem::path& to) {
  std::error_code ec;
  return RenamePatiently(from, to, ec);
}

// Whether a rename was refused because the two folders are on two disks (one of them is a link).
bool OnTwoDisks([[maybe_unused]] const std::filesystem::path& from,
                [[maybe_unused]] const std::filesystem::path& to, const std::error_code& refused) {
  if (refused == std::errc::cross_device_link) {
    return true;
  }
#if REX_PLATFORM_WIN32
  // Windows says "access denied" for a folder.
  std::error_code ec_from, ec_to;
  const auto real_from = std::filesystem::canonical(from.parent_path(), ec_from);
  const auto real_to = std::filesystem::canonical(to.parent_path(), ec_to);
  return !ec_from && !ec_to && real_from.root_name() != real_to.root_name();
#else
  return false;
#endif
}

// Copies one file. Plain reads and writes only: a disk that refuses rights,
// times or attributes (std::filesystem::copy gives up there) still takes the contents.
bool CopyFileOver(const std::filesystem::path& from, const std::filesystem::path& to,
                  std::error_code& ec) {
  errno = 0;
  FILE* in = OpenStream(from, "rb");
  FILE* out = in ? OpenStream(to, "wb") : nullptr;
  bool copied = out != nullptr;
  std::vector<char> part(256 * 1024);
  while (copied) {
    const size_t count = fread(part.data(), 1, part.size(), in);
    if (count == 0) {
      copied = !ferror(in);
      break;
    }
    copied = fwrite(part.data(), 1, count, out) == count;
  }
  copied = copied && fflush(out) == 0;
  const int error = errno;
  if (in) {
    fclose(in);
  }
  if (out && fclose(out) != 0) {
    copied = false;
  }
  if (!copied) {
    ec = std::error_code(error ? error : EIO, std::generic_category());
  }
  return copied;
}

void CopyTreeOnce(const std::filesystem::path& from, const std::filesystem::path& to,
                  std::error_code& ec) {
  std::error_code ignored;
  std::filesystem::remove_all(to, ignored);
  std::filesystem::create_directories(to, ec);
  if (ec) {
    return;
  }
  std::vector<std::filesystem::path> made_files, made_folders;
  std::filesystem::recursive_directory_iterator it(from, ec), end;
  while (!ec && it != end) {
    const auto target = to / it->path().lexically_relative(from);
    if (it->is_directory(ignored)) {
      std::filesystem::create_directories(target, ec);
      made_folders.push_back(target);
    } else if (it->path().filename() != kWholeMarkerName) {
      CopyFileOver(it->path(), target, ec);
      made_files.push_back(target);
    }
    if (!ec) {
      it.increment(ec);
    }
  }
  // Flushed only now: a copy that has to start again costs no flush.
  if (!ec && !SyncFiles(made_files, /*ours=*/true)) {
    ec = std::make_error_code(std::errc::io_error);
  }
  for (const auto& folder : made_folders) {
    if (!ec && !SyncPath(folder)) {
      ec = std::make_error_code(std::errc::io_error);
    }
  }
}

// Copies a package's files into the new folder `to`. They are on the disk when this returns; `to`
// itself is the caller's to flush, once it is complete. A file that goes away between the listing
// and the copy (the host's own sidecar is written as .tmp and renamed) makes the copy start again.
bool CopyTree(const std::filesystem::path& from, const std::filesystem::path& to,
              std::error_code& ec) {
  for (int attempt = 0; attempt < 20; ++attempt) {
    ec.clear();
    CopyTreeOnce(from, to, ec);
    if (ec != std::errc::no_such_file_or_directory) {
      break;
    }
  }
  return !ec;
}

bool MakeMarker(const std::filesystem::path& path) {
  FILE* marker = OpenStream(path, "wb");
  return marker && fclose(marker) == 0;
}

std::set<std::filesystem::path> FilesBelow(const std::filesystem::path& root, std::error_code& ec) {
  std::set<std::filesystem::path> files;
  for (std::filesystem::recursive_directory_iterator it(root, ec), end; !ec && it != end;
       it.increment(ec)) {
    std::error_code type_ec;
    if (!it->is_directory(type_ec) && it->path().filename() != kWholeMarkerName) {
      files.insert(it->path().lexically_relative(root));
    }
  }
  return files;
}

// How the copy's file stands to the package's: the same, the package's cut short, or anything else.
enum class Compared { kSame, kCopyIsCutShort, kPackageIsShorter, kDifferent };

Compared CompareFiles(const std::filesystem::path& copy, const std::filesystem::path& package) {
  std::ifstream file_a(copy, std::ios::binary), file_b(package, std::ios::binary);
  if (!file_a || !file_b) {
    return Compared::kDifferent;
  }
  const std::istreambuf_iterator<char> end;
  std::istreambuf_iterator<char> a(file_a), b(file_b);
  while (a != end && b != end && *a == *b) {
    ++a;
    ++b;
  }
  if (a == end) {
    return b == end ? Compared::kSame : Compared::kCopyIsCutShort;
  }
  std::error_code ec_a, ec_b;
  const auto size_a = std::filesystem::file_size(copy, ec_a);
  const auto size_b = std::filesystem::file_size(package, ec_b);
  return !ec_a && !ec_b && size_b < size_a ? Compared::kPackageIsShorter : Compared::kDifferent;
}

// What a copy is worth beside the package, which matters when it has no whole marker: Builds before
// the marker made and removed their copy in place, so a session that ended then left half of one
// beside a good save.
enum class CopyWorth { kSame, kBetter, kDoubtful };

CopyWorth JudgeCopy(const std::filesystem::path& pending,
                    const std::filesystem::path& package_path) {
  std::error_code ec_copy, ec_package;
  const auto copy = FilesBelow(pending, ec_copy);
  const auto package = FilesBelow(package_path, ec_package);
  if (ec_copy || ec_package ||
      !std::includes(copy.begin(), copy.end(), package.begin(), package.end())) {
    return CopyWorth::kDoubtful;  // The save has a file the copy lacks.
  }
  bool same = copy.size() == package.size();
  bool better = !same;  // The save lacks a file the copy has.
  for (const auto& name : package) {
    switch (CompareFiles(pending / name, package_path / name)) {
      case Compared::kSame:
        continue;
      case Compared::kCopyIsCutShort:
        return CopyWorth::kDoubtful;
      case Compared::kPackageIsShorter:
        better = true;
        [[fallthrough]];
      case Compared::kDifferent:
        same = false;
        break;
    }
  }
  return same ? CopyWorth::kSame : better ? CopyWorth::kBetter : CopyWorth::kDoubtful;
}

bool FileState(const std::filesystem::path& path, uintmax_t& size,
               std::filesystem::file_time_type& time) {
  std::error_code size_ec, time_ec;
  size = std::filesystem::file_size(path, size_ec);
  time = std::filesystem::last_write_time(path, time_ec);
  return !size_ec && !time_ec;
}

// Puts the package's written files on the disk.
bool SyncPackage(const std::filesystem::path& package_path, const WrittenPackage& state) {
  std::vector<std::filesystem::path> written;
  std::error_code ec;
  for (std::filesystem::recursive_directory_iterator it(package_path, ec), end; !ec && it != end;
       it.increment(ec)) {
    const auto known = state.before.find(it->path().lexically_relative(package_path));
    uintmax_t size = 0;
    std::filesystem::file_time_type time;
    if (known != state.before.end() && FileState(it->path(), size, time) &&
        known->second == std::pair(size, time)) {
      continue;
    }
    written.push_back(it->path());
  }
  const bool synced = SyncFiles(written, /*ours=*/false) && SyncPath(package_path);
  if (state.created) {
    SyncPath(package_path.parent_path());  // Its name is new there.
  }
  return synced;
}

// Something that may be the only good state of a save, kept where nothing reads or deletes it.
bool KeepAside(const std::filesystem::path& what, const std::filesystem::path& package_path,
               const char* why) {
  std::error_code ec;
  const auto pending = PendingPath(package_path);
  for (int number = 1; number < 1000; ++number) {
    const auto kept = PendingSibling(pending, std::format(".kept-{}", number));
    if (std::filesystem::exists(kept, ec)) {
      continue;
    }
    bool moved = RenamePatiently(what, kept, ec);
    if (!moved && OnTwoDisks(what, kept, ec)) {
      const auto partial = PendingSibling(pending, ".partial");
      moved = CopyTree(what, partial, ec) && RenamePatiently(partial, kept, ec);
      if (moved) {
        std::filesystem::remove_all(what, ec);
      }
    }
    if (moved) {
      REXSYS_WARN("Content package {}: {}; it is kept in {}", rex::string::PathToUTF8(package_path),
                  why, rex::string::PathToUTF8(kept));
      return true;
    }
    break;
  }
  REXSYS_ERROR("Content package {}: {}, and {} could not be moved aside ({})",
               rex::string::PathToUTF8(package_path), why, rex::string::PathToUTF8(what),
               ec.message());
  return false;
}

// Makes the name `.done` free. What cannot be deleted there would block every later save of that
// name.
std::filesystem::path FreeDone(const std::filesystem::path& package_path) {
  std::error_code ec;
  const auto done = PendingSibling(PendingPath(package_path), ".done");
  std::filesystem::remove_all(done, ec);
  if (std::filesystem::exists(done, ec)) {
    KeepAside(done, package_path, "something deleted before could not be removed");
  }
  return done;
}

// The copy is no longer wanted. It goes under another name first, so that a session that ends while
// it is being deleted never leaves half a copy to be put back. False when it is still there and
// will be put back.
bool EndPending(const std::filesystem::path& package_path) {
  std::error_code ec;
  const auto pending = PendingPath(package_path);
  if (!std::filesystem::exists(pending, ec)) {
    return true;
  }
  const auto done = FreeDone(package_path);
  if (RenamePatiently(pending, done)) {
    SyncPath(pending.parent_path());
    std::filesystem::remove_all(done, ec);
    return true;
  }
  if (MakeMarker(pending / kDoneMarkerName)) {
    return true;  // RestorePending takes it for done.
  }
  REXSYS_ERROR(
      "Content package {}: the copy of its last state at {} could not be removed and will be "
      "put back at the next open",
      rex::string::PathToUTF8(package_path), rex::string::PathToUTF8(pending));
  return false;
}

// Puts the copy in the package's place. Both are whole folders: two renames need no room on a full
// disk. A session that ends between them leaves `.replaced` and no package; RecoverFolder finishes
// the job.
bool SwapIn(const std::filesystem::path& pending, const std::filesystem::path& package_path,
            bool whole, std::error_code& ec) {
  const auto replaced = PendingSibling(pending, ".replaced");
  std::error_code ignored;
  const bool had_package = std::filesystem::exists(package_path, ignored);
  if (had_package) {
    std::filesystem::remove_all(replaced, ignored);
  }
  if (!had_package || RenamePatiently(package_path, replaced, ec)) {
    if (RenamePatiently(pending, package_path, ec)) {
      SyncPath(package_path.parent_path());
      std::filesystem::remove(package_path / kWholeMarkerName, ignored);
      if (whole || !std::filesystem::exists(replaced, ignored)) {
        std::filesystem::remove_all(replaced, ignored);
      } else {
        KeepAside(replaced, package_path, "the state that was replaced");
      }
      return true;
    }
    if (had_package) {
      RenamePatiently(replaced, package_path);
    }
  }
  if (!OnTwoDisks(pending, package_path, ec)) {
    return false;
  }
  // The type folder is on another disk (a link): the copy is copied there, then renamed there. The
  // copy itself stays until that is done, and an empty `.replaced` tells RecoverFolder that it is
  // not done.
  const auto incoming =
      package_path.parent_path() /
      rex::string::to_path("." + rex::string::PathToUTF8(package_path.filename()) +
                           std::string(kIncomingSuffix));
  if (!CopyTree(pending, incoming, ec) || !SyncPath(incoming)) {
    std::filesystem::remove_all(incoming, ignored);
    return false;
  }
  std::filesystem::create_directories(replaced, ec);
  if (ec || (had_package && !whole &&
             !KeepAside(package_path, package_path, "the state that was replaced"))) {
    std::filesystem::remove_all(incoming, ignored);
    return false;
  }
  SyncPath(pending.parent_path());
  std::filesystem::remove_all(package_path, ec);
  if (ec || !RenamePatiently(incoming, package_path, ec)) {
    return false;  // The copy still waits.
  }
  SyncPath(package_path.parent_path());
  EndPending(package_path);
  std::filesystem::remove_all(replaced, ignored);
  return true;
}

// Puts the copy back, if there is one. False when it could not be: the copy is still there then.
bool RestorePending(const std::filesystem::path& package_path, const char* why) {
  std::lock_guard<std::recursive_mutex> lock(g_pending_mutex);
  std::error_code ec;
  const auto pending = PendingPath(package_path);
  if (!std::filesystem::exists(pending, ec)) {
    return true;
  }
  if (std::filesystem::exists(pending / kDoneMarkerName, ec)) {
    return RenamePatiently(pending, FreeDone(package_path));
  }
  if (std::filesystem::exists(pending / kCreatedMarkerName, ec)) {
    std::filesystem::remove_all(package_path, ec);
    if (std::filesystem::exists(package_path, ec)) {
      REXSYS_ERROR("Content package {} was created but {}, and could not be removed",
                   rex::string::PathToUTF8(package_path), why);
      return false;
    }
    EndPending(package_path);
    REXSYS_WARN("Content package {} was created but {}: removed",
                rex::string::PathToUTF8(package_path), why);
    return true;
  }
  const bool whole = std::filesystem::exists(pending / kWholeMarkerName, ec);
  if (!whole) {
    const auto files = FilesBelow(pending, ec);
    if (!ec && files.empty()) {
      EndPending(package_path);  // Nothing was copied yet.
      return true;
    }
  }
  if (std::filesystem::exists(package_path, ec)) {
    const auto worth = JudgeCopy(pending, package_path);
    if (worth == CopyWorth::kSame) {
      EndPending(package_path);
      return true;
    }
    if (!whole && worth == CopyWorth::kDoubtful) {
      KeepAside(pending, package_path,
                "an old copy of it may be only half a copy, so the save stays as it is");
      return true;
    }
  }
  if (!SwapIn(pending, package_path, whole, ec)) {
    REXSYS_ERROR(
        "Content package {}: {}, and its last state could not be put back ({}); it is kept in {}",
        rex::string::PathToUTF8(package_path), why, ec.message(), rex::string::PathToUTF8(pending));
    return false;
  }
  REXSYS_WARN("Content package {}: {}; put back to the state it opened in",
              rex::string::PathToUTF8(package_path), why);
  return true;
}

}  // namespace

bool PackageJournal::IsOwnName(std::string_view name) {
  return name.starts_with('.') && name.ends_with(kIncomingSuffix);
}

void PackageJournal::SetWritten(const std::filesystem::path& package_path, WrittenPackage state) {
  std::lock_guard<std::mutex> lock(mutex_);
  written_[package_path] = std::move(state);
}

std::optional<WrittenPackage> PackageJournal::GetWritten(
    const std::filesystem::path& package_path) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto it = written_.find(package_path);
  return it == written_.end() ? std::nullopt : std::optional(it->second);
}

void PackageJournal::ForgetWritten(const std::filesystem::path& package_path) {
  std::lock_guard<std::mutex> lock(mutex_);
  written_.erase(package_path);
}

bool PackageJournal::IsWriting() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return !written_.empty();
}

bool PackageJournal::Recover(const std::filesystem::path& package_path) {
  if (RestorePending(package_path, kLeftOpen)) {
    return true;
  }
  failed_ = true;
  return false;
}

void PackageJournal::RecoverFolder(const std::filesystem::path& package_root) {
  std::error_code ec;
  constexpr std::string_view kReplaced = ".replaced";
  constexpr std::string_view kDone = ".done";
  const auto type_dir = PendingPath(package_root / "x").parent_path();
  std::vector<std::filesystem::path> names;
  for (std::filesystem::directory_iterator it(type_dir, ec), end; !ec && it != end;
       it.increment(ec)) {
    names.push_back(it->path().filename());
  }
  for (const auto& file_name : names) {
    const std::string name = rex::string::PathToUTF8(file_name);
    if (name.size() > kReplaced.size() + 1 && name.front() == '.' && name.ends_with(kReplaced)) {
      // A package whose name a session left empty between the two renames of SwapIn.
      const auto package_path =
          package_root / rex::string::to_path(name.substr(1, name.size() - 1 - kReplaced.size()));
      if (!std::filesystem::exists(package_path, ec)) {
        RestorePending(package_path, kLeftOpen);
      }
    } else if (name.size() > kDone.size() + 1 && name.front() == '.' && name.ends_with(kDone)) {
      // Of a session that ended while it deleted. A copy that has neither its package nor
      // `.replaced` beside it was the deleted package's. One of a package that is only out of reach
      // stays.
      std::lock_guard<std::recursive_mutex> lock(g_pending_mutex);
      const auto package_path =
          package_root / rex::string::to_path(name.substr(1, name.size() - 1 - kDone.size()));
      if (std::filesystem::is_directory(package_root, ec) &&
          !std::filesystem::exists(package_path, ec) && !ec &&
          !std::filesystem::exists(PendingSibling(PendingPath(package_path), kReplaced), ec) &&
          !ec) {
        EndPending(package_path);
      }
      std::filesystem::remove_all(type_dir / file_name, ec);
    } else if (std::filesystem::exists(type_dir / file_name / kCreatedMarkerName, ec) &&
               !GetWritten(package_root / file_name)) {
      RestorePending(package_root / file_name,
                     kLeftOpen);  // A new package that was never finished.
    }
  }
}

PackageJournal::NewPackage PackageJournal::StartNew(const std::filesystem::path& package_path) {
  // A copy without its package is either half put back (RecoverFolder) or of a package somebody
  // deleted from outside, which must not come back over the new one.
  std::lock_guard<std::recursive_mutex> lock(g_pending_mutex);
  std::error_code ec;
  const auto pending = PendingPath(package_path);
  const auto replaced = PendingSibling(pending, ".replaced");
  if (std::filesystem::exists(replaced, ec)) {
    if (std::filesystem::exists(pending, ec)) {
      if (RestorePending(package_path, kLeftOpen) && std::filesystem::exists(package_path, ec)) {
        return NewPackage::kExists;
      }
      failed_ = true;
      return NewPackage::kRefused;
    }
    // Left over from a package that is gone since. It must not block the name.
    KeepAside(replaced, package_path, "a replaced state of a deleted package was left");
  }
  EndPending(package_path);
  Begin(package_path, /*created=*/true);
  std::filesystem::create_directories(package_path, ec);
  if (ec) {
    EndPending(package_path);
    ForgetWritten(package_path);
    failed_ = true;
    return NewPackage::kRefused;
  }
  return NewPackage::kReady;
}

// Deletes a package and what waits for it. One rename takes it out of the listed folder under the
// name that owns nothing, so a session that ends part-way leaves the whole package or none.
// `.replaced` goes before it (without it no listing puts a copy back), the copy after it (until
// then it can still make a package whole). A rename the host refuses changes nothing. Only where
// the saves are on another disk are the files deleted in place; a session that ends in that can
// still leave half a package. A session that ends just before the rename leaves the old state
// listed, to be put back whole. One that ends after it can leave the copy: RecoverFolder drops it
// while `.done` is there. Past that it stays until a new package gets the name; the guest cannot
// open it, XamContentCreate opens only a package that exists. True when there was a package; `ec`
// says whether it could not be deleted.
bool PackageJournal::Remove(const std::filesystem::path& package_path, std::error_code& ec) {
  std::lock_guard<std::recursive_mutex> lock(g_pending_mutex);
  std::error_code ignored;
  const auto pending = PendingPath(package_path);
  ForgetWritten(package_path);
  std::filesystem::remove_all(PendingSibling(pending, ".replaced"), ignored);
  const bool had_package = std::filesystem::exists(package_path, ignored);
  if (had_package) {
    std::filesystem::create_directories(pending.parent_path(), ignored);
    const auto done = FreeDone(package_path);
    if (RenamePatiently(package_path, done, ec)) {
      SyncPath(pending.parent_path());
      SyncPath(package_path.parent_path());
      std::filesystem::remove_all(done, ignored);
    } else if (OnTwoDisks(package_path, done, ec)) {
      ec.clear();
      std::filesystem::remove_all(package_path, ec);
    }
    if (ec) {
      return true;
    }
  }
  EndPending(package_path);
  return had_package;
}

bool PackageJournal::Begin(const std::filesystem::path& package_path, bool created) {
  std::lock_guard<std::recursive_mutex> lock(g_pending_mutex);
  std::error_code ec;
  const auto pending = PendingPath(package_path);
  const auto partial = PendingSibling(pending, ".partial");
  WrittenPackage state;
  state.created = created;
  std::filesystem::remove_all(partial, ec);
  if (!created) {
    std::filesystem::remove_all(PendingSibling(pending, ".replaced"), ec);
    std::filesystem::remove(package_path / kWholeMarkerName, ec);
    for (const auto& name : FilesBelow(package_path, ec)) {
      auto& known = state.before[name];
      if (!FileState(package_path / name, known.first, known.second)) {
        state.before.erase(name);
      }
    }
  }
  ec.clear();
  std::filesystem::create_directories(created ? partial : pending.parent_path(), ec);
  // The marker goes in last: a folder that has it is a whole copy.
  const bool made =
      !ec &&
      (created ? MakeMarker(partial / kCreatedMarkerName)
               : CopyTree(package_path, partial, ec) && MakeMarker(partial / kWholeMarkerName)) &&
      SyncPath(partial) && RenamePatiently(partial, pending, ec);
  if (!made) {
    REXSYS_ERROR("Content package {}: its last state could not be copied aside ({}); {}",
                 rex::string::PathToUTF8(package_path), ec ? ec.message() : "write error",
                 created ? "this new package is unprotected" : "nothing is written to it");
    std::filesystem::remove_all(partial, ec);
    if (!created) {
      failed_ = true;
      return false;
    }
  } else {
    SyncPath(pending.parent_path());
  }
  SetWritten(package_path, std::move(state));
  return made;
}

// The guest closed the package: its copy goes, unless a write failed. False when what the guest
// wrote is not in the package now.
bool PackageJournal::Finish(const std::filesystem::path& package_path, bool write_failed) {
  std::lock_guard<std::recursive_mutex> lock(g_pending_mutex);
  const auto state = GetWritten(package_path);
  if (!state) {
    if (write_failed) {
      failed_ = true;
    }
    return !write_failed;  // Nothing was written.
  }
  std::error_code ec;
  bool written = !write_failed && SyncPackage(package_path, *state);
  if (written) {
    if (!EndPending(package_path)) {
      written = false;  // The next open puts the old state back, so the player is told now.
      failed_ = true;
    }
  } else {
    failed_ = true;
    if (std::filesystem::exists(PendingPath(package_path), ec)) {
      RestorePending(package_path, "a write to it failed");
    } else if (state->created) {
      std::filesystem::remove_all(package_path, ec);  // It never had a whole state.
    } else {
      REXSYS_ERROR(
          "Content package {}: a write to it failed, and the copy of its last state is gone",
          rex::string::PathToUTF8(package_path));
    }
  }
  ForgetWritten(package_path);
  return written;
}

}  // namespace rex::xam
