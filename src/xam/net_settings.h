/**
 * @file        xam/net_settings.h
 * @brief       Settings of the title's network calls
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <rex/setting.h>

namespace rex::xam {

/** The settings of the title's network calls. The XAM module owns and registers them. */
class NetSettings final : public SettingOwner {
 public:
  NetSettings() : SettingOwner("net") {}

  REX_SETTING(bool, open_ports, false,
              "Other machines can reach the ports the title opens. When false, the title binds "
              "and listens on the loopback address only, and reaches no other machine itself",
              kNoSave);
};

}  // namespace rex::xam
