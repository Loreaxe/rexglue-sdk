/**
 * @file        filesystem/guarded_layer.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "filesystem/guarded_layer.h"

#include <format>
#include <optional>
#include <span>
#include <string>
#include <utility>

#include <rex/filesystem/file_system_error.h>

namespace rex::filesystem {

namespace {

rex::Error Refused(std::string_view path) {
  return BuildError(FileSystemError::kAccessDenied,
                    std::format("the change of '{}' is refused by the owner of the mount", path));
}

/** Reports the refused writes of a stream. The node is told here, as the inner stream has none. */
class GuardedStream final : public NodeStream {
 public:
  GuardedStream(std::unique_ptr<NodeStream> inner, std::shared_ptr<IWriteGuard> guard,
                std::string path)
      : inner_(std::move(inner)), guard_(std::move(guard)), path_(std::move(path)) {}

  [[nodiscard]] Result<size_t> Read(std::span<u8> buffer, u64 offset) override {
    return inner_->Read(buffer, offset);
  }

  // Asked at every write, as the owner may be done with the folder while the title still holds the
  // file open.
  [[nodiscard]] Result<size_t> Write(std::span<const u8> buffer, u64 offset) override {
    if (!guard_->BeforeChange()) {
      return Err<size_t>(Refused(path_));
    }
    auto written = inner_->Write(buffer, offset);
    if (!written) {
      guard_->OnWriteFailed(path_);
    } else if (*written != 0 && node_) {
      node_->GrowSize(offset + *written);
    }
    return written;
  }

  [[nodiscard]] Result<void> SetLength(u64 length) override {
    if (!guard_->BeforeChange()) {
      return Err(Refused(path_));
    }
    auto set = inner_->SetLength(length);
    if (!set) {
      guard_->OnWriteFailed(path_);
    } else if (node_) {
      node_->SetSize(length);
    }
    return set;
  }

  [[nodiscard]] Result<void> Flush() override {
    auto flushed = inner_->Flush();
    if (!flushed) {
      guard_->OnWriteFailed(path_);
    }
    return flushed;
  }

  [[nodiscard]] Result<std::span<const u8>> View() override { return inner_->View(); }

  [[nodiscard]] std::optional<u64> GetSize() const override { return inner_->GetSize(); }

 private:
  std::unique_ptr<NodeStream> inner_;
  std::shared_ptr<IWriteGuard> guard_;
  std::string path_;
};

}  // namespace

GuardedLayer::GuardedLayer(std::unique_ptr<Layer> inner, std::shared_ptr<IWriteGuard> guard)
    : inner_(std::move(inner)), guard_(std::move(guard)) {}

Result<std::unique_ptr<NodeStream>> GuardedLayer::Open(std::string_view path, Access access) {
  if (!CanWrite(access) && !HasFlags(access, Access::kAllAccess)) {
    return inner_->Open(path, access);
  }
  if (!guard_->BeforeChange()) {
    return Err<std::unique_ptr<NodeStream>>(Refused(path));
  }
  auto opened = inner_->Open(path, access);
  if (!opened) {
    guard_->OnWriteFailed(path);
    return opened;
  }
  return std::unique_ptr<NodeStream>(
      std::make_unique<GuardedStream>(*std::move(opened), guard_, std::string(path)));
}

Result<LayerEntry> GuardedLayer::Create(std::string_view path, FileAttributes attributes) {
  if (!guard_->BeforeChange()) {
    return Err<LayerEntry>(Refused(path));
  }
  auto created = inner_->Create(path, attributes);
  if (created) {
    guard_->OnRemade(path);
  } else if (CodeOf(created.error()) != FileSystemError::kExists) {
    guard_->OnWriteFailed(path);
  }
  return created;
}

Result<void> GuardedLayer::Remove(std::string_view path) {
  if (!guard_->BeforeChange()) {
    return Err(Refused(path));
  }
  return inner_->Remove(path);
}

Result<void> GuardedLayer::Move(std::string_view from, std::string_view to, bool replace_existing) {
  if (!guard_->BeforeChange()) {
    return Err(Refused(from));
  }
  return inner_->Move(from, to, replace_existing);
}

Result<void> GuardedLayer::Truncate(std::string_view path) {
  if (!guard_->BeforeChange()) {
    return Err(Refused(path));
  }
  auto truncated = inner_->Truncate(path);
  if (truncated) {
    guard_->OnRemade(path);
  } else {
    guard_->OnWriteFailed(path);
  }
  return truncated;
}

}  // namespace rex::filesystem
