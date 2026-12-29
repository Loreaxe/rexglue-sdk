/**
 * @file        xam/rexnet_settings.h
 * @brief       Settings of RexNet, the peer to peer network of the title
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

/** The settings of RexNet. The XAM module owns and registers them when it is built with RexNet. */
class RexNetSettings final : public SettingOwner {
 public:
  RexNetSettings() : SettingOwner("rexnet") {}

  REX_SETTING(bool, enabled, true, "Play over RexNet, which connects the players directly");
  REX_SETTING(std::string, display_name, "",
              "Name shown to friends, at most 32 bytes. A name set in the overlay wins");
  REX_SETTING(std::string, bootstrap, "amino",
              "First contacts of the peer search: amino for the public IPFS set, none, or "
              "multiaddrs separated by commas");
  REX_SETTING(bool, syslink, false,
              "Carry System Link over RexNet instead of the local network, which gives a title "
              "without internet play internet play");
  REX_SETTING(bool, force_tunnel, false,
              "Skip the direct connection and send game traffic over the control connection, to "
              "test the path of a player whose router allows nothing else",
              kNoSave, kDebugOnly);
  REX_SETTING(
      bool, loopback_only, false,
      "Keep RexNet and the ports of the title on this machine, for tests: no mDNS, no UPnP, "
      "no relays and no bootstrap. Two copies meet through rexnet.connect",
      kNoSave, kDebugOnly);
  REX_SETTING(u32, listen_port, 0,
              "Port of the control connection, 0 for any free one. A fixed port keeps a port "
              "forward and an address given to a friend valid",
              Range{0, 65535});
  REX_SETTING(u32, game_port, 0, "UDP port of the game traffic, 0 for any free one",
              Range{0, 65535});
  REX_SETTING(std::string, connect, "",
              "Players to connect to when the network starts, as host:port or multiaddrs separated "
              "by commas");
  REX_SETTING(u32, idle_wait_ms, 0,
              "Longest sleep of the network threads while nothing happens in milliseconds, 0 for "
              "the default",
              Range{0, 1000}, kDebugOnly);
};

}  // namespace rex::xam
