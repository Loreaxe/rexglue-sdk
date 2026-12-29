/**
 * @file        xam/package_journal.h
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <atomic>
#include <filesystem>
#include <map>
#include <mutex>
#include <optional>
#include <string_view>
#include <system_error>
#include <utility>

#include <rex/types.h>
#include <rex/utility.h>

namespace rex::xam {

/** One package this session is changing. */
struct WrittenPackage {
  bool created = false;
  /** Size and time of each file before the first change. What still has both was not written. */
  std::map<std::filesystem::path, std::pair<std::uintmax_t, std::filesystem::file_time_type>>
      before;
};

/**
 * Keeps a content package whole. A title opens a package, writes its files in place and closes it.
 * A process that ends between the two, or a write the host refuses, must not cost the package that
 * was there:
 *  - before the first change to an open package it is copied aside. A package that cannot be copied
 * is not changed at all, the write of the title fails.
 *  - the close drops the copy only when every write went through and is on the disk. Else the copy
 * is put back, and stays for the next open when even that fails.
 *  - a copy that is still there at the next open means the last session never closed the package.
 * It is put back before the title sees it. A package created in that open had no earlier state and
 * is removed.
 *
 * The copies live beside the content types, <title folder>/refii-pending/<type>/<name>, where no
 * listing looks. A copy is made as .<name>.partial, gets the whole marker as its last file and only
 * then its name. It is taken away as .<name>.done, and the package it replaces waits as
 * .<name>.replaced. A copy without the marker is from an older build and may be half a copy: it
 * never replaces a package that is more complete, and what it replaces, or it itself, is kept as
 * .<name>.kept-<n>. The names are on the disks of players and do not change.
 *
 * The calls take their own locks and log. Do not call them with the lock of the content manager
 * held.
 */
class PackageJournal : public NonCopyable {
 public:
  /** Reports whether a folder beside the packages is a copy in progress and no package. */
  [[nodiscard]] static bool IsOwnName(std::string_view name);

  /**
   * Puts back a package the last session left part written. Call it before the package is opened.
   *
   * @return False when it could not be put back. The copy is still there then.
   */
  [[nodiscard]] bool Recover(const std::filesystem::path& package_path);

  /**
   * Finishes in a folder of packages what the last session left. Call it before the folder is
   * listed.
   *
   * @param package_root The folder that holds the packages of one content type.
   */
  void RecoverFolder(const std::filesystem::path& package_root);

  /** What StartNew found. */
  enum class NewPackage : u8 {
    kReady,   /**< The folder of the package exists and is recorded. */
    kExists,  /**< An unfinished put back brought the package back. */
    kRefused, /**< The host refused. */
  };

  /**
   * Creates the folder of a package that does not exist, and records that it is not finished.
   *
   * @param package_path The folder to create.
   */
  [[nodiscard]] NewPackage StartNew(const std::filesystem::path& package_path);

  /**
   * Copies an existing package aside before its first change.
   *
   * @return False when no copy could be made. The package must not be changed then.
   */
  [[nodiscard]] bool StartChange(const std::filesystem::path& package_path) {
    return Begin(package_path, false);
  }

  /**
   * Ends the changes of a package after its files are closed or its mount is gone.
   *
   * @param write_failed True when the host refused a write to it.
   * @return False when what the title wrote is not in the package now.
   */
  [[nodiscard]] bool Finish(const std::filesystem::path& package_path, bool write_failed);

  /**
   * Deletes a package with its copy, whole or not at all.
   *
   * @param ec Set when the package could not be deleted.
   * @return True when there was a package.
   */
  bool Remove(const std::filesystem::path& package_path, std::error_code& ec);

  /** Reports whether a package is part written. */
  [[nodiscard]] bool IsWriting() const;

  /** Notes that the host refused to store a package. */
  void NoteFailure() { failed_ = true; }

  /** Returns whether the host refused to store a package since the last call. */
  [[nodiscard]] bool TakeFailure() { return failed_.exchange(false); }

 private:
  bool Begin(const std::filesystem::path& package_path, bool created);
  void SetWritten(const std::filesystem::path& package_path, WrittenPackage state);
  std::optional<WrittenPackage> GetWritten(const std::filesystem::path& package_path) const;
  void ForgetWritten(const std::filesystem::path& package_path);

  mutable std::mutex mutex_;
  std::map<std::filesystem::path, WrittenPackage> written_;
  std::atomic<bool> failed_{false};
};

}  // namespace rex::xam
