/**
 * @file        filesystem/guarded_layer.h
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <memory>
#include <string_view>
#include <vector>

#include <rex/filesystem/mount.h>

#include "filesystem/layer.h"

namespace rex::filesystem {

/** Asks an IWriteGuard before each change of a writable layer and tells it what the host refused.
 */
class GuardedLayer final : public Layer {
 public:
  /**
   * @param inner The writable layer.
   * @param guard The guard. Open streams share it.
   */
  GuardedLayer(std::unique_ptr<Layer> inner, std::shared_ptr<IWriteGuard> guard);

  [[nodiscard]] bool IsWritable() const override { return inner_->IsWritable(); }
  [[nodiscard]] bool CanChange() const override { return inner_->CanChange(); }
  [[nodiscard]] VolumeStat GetVolume() const override { return inner_->GetVolume(); }
  [[nodiscard]] Result<LayerEntry> Stat(std::string_view path) override {
    return inner_->Stat(path);
  }
  [[nodiscard]] Result<std::vector<LayerEntry>> List(std::string_view path) override {
    return inner_->List(path);
  }
  [[nodiscard]] Result<std::unique_ptr<NodeStream>> Open(std::string_view path,
                                                         Access access) override;
  [[nodiscard]] Result<LayerEntry> Create(std::string_view path,
                                          FileAttributes attributes) override;
  [[nodiscard]] Result<void> Remove(std::string_view path) override;
  [[nodiscard]] Result<void> Move(std::string_view from, std::string_view to,
                                  bool replace_existing) override;
  [[nodiscard]] Result<void> Truncate(std::string_view path) override;

 private:
  std::unique_ptr<Layer> inner_;
  std::shared_ptr<IWriteGuard> guard_;
};

}  // namespace rex::filesystem
