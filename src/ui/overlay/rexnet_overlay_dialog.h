/**
 * @file        ui/overlay/rexnet_overlay_dialog.h
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */
#pragma once

#include <rex/ui/ui_system.h>

namespace rex::ui {

struct ModuleOverlayContext;

/** Friends, invites, peers and direct connects of RexNet. */
class RexNetOverlayDialog : public DialogBase {
 public:
  explicit RexNetOverlayDialog(const ModuleOverlayContext& context);
  ~RexNetOverlayDialog() override;

  bool Draw(ImGuiIO& io) override;

 private:
  const ModuleOverlayContext& context_;
  char connect_buf_[256] = {};
  char add_friend_buf_[128] = {};  // fits a named REXN code or base58 id
  bool add_friend_error_ = false;
  char name_buf_[25] = {};  // 24 chars + NUL
  bool name_seeded_ = false;
};

}  // namespace rex::ui
