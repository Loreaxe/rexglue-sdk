/**
 * @file        rex/ui/overlay/rexnet_overlay.h
 * @brief       What the RexNet overlay shows and what it can ask for.
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 *
 * The UI module does not link the module that runs RexNet. The overlay asks
 * for IRexNetPanel instead, which the XAM module serves when it is built with
 * RexNet. A project's own menu can use the same interface.
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <rex/module.h>

namespace rex::ui {

struct RexNetOverlayStatus {
  bool active = false;
  std::string peer_id;      // base58 identity
  std::string friend_code;  // REXN-… rendering of the same identity
  // Our confirmed directly dialable public endpoints (host:port), from UPnP or
  // AutoNAT. Hand one to a peer for a manual direct connect. Empty until a
  // reachable address is confirmed (e.g. router has UPnP off).
  std::vector<std::string> public_endpoints;
  // System Link routing (rexnet.syslink). false = LAN only (real network, the
  // default); true = broadcasts route over RexNet so a LAN-only title plays
  // over the internet. Mirrored so the UI toggle reflects the live setting.
  bool syslink_over_wan = false;
  uint32_t friend_count = 0;
  bool session_active = false;
  std::string session_kind;  // "public" / "private" / ""
  struct Peer {
    std::string virtual_ip;  // "10.77.x.y"
    std::string status;      // "connected" / "pending" / "lost" / "idle"
    // Safe to render as-is (§17.2): a friend's own name, else a pseudonym.
    std::string name;
    bool is_friend = false;
  };
  std::vector<Peer> peers;

  /// Ambient shard roster (§17.3). Empty when the title has not opted in.
  struct ShardMember {
    std::string name;  // §17.2-resolved: friend name or pseudonym
    bool is_friend = false;
    uint8_t state = 0;  // 0 offline, 1 online, 2 in-game, 3 joinable
    bool has_session = false;
  };
  std::vector<ShardMember> shard_members;

  std::string display_name;  // local self-asserted name (may be empty)

  // Every action names a peer by its base58 id.
  struct Friend {
    std::string peer_id;
    std::string name;  // presence display name; empty until seen
    bool online = false;
    uint32_t title_id = 0;   // last presence, 0 = unknown
    std::string title_name;  // advertised game name, may be empty
  };
  std::vector<Friend> friends;
  struct FriendRequest {
    std::string peer_id;
    std::string name;  // requester's self-asserted name
    std::string note;
  };
  std::vector<FriendRequest> friend_requests;
  struct Invite {
    std::string peer_id;
    std::string name;  // inviter presence name if known
    uint32_t title_id = 0;
  };
  std::vector<Invite> invites;
};

/** The state of RexNet for a menu, and the actions a menu offers. Any thread. */
REX_DECLARE_INTERFACE(IRexNetPanel, 1)
  /** Returns the current state. It is inactive while RexNet does not run. */
  virtual RexNetOverlayStatus GetStatus() = 0;

  /** Dials an address the player pasted, host:port or a full multiaddr. */
  virtual void ConnectManual(const std::string& multiaddr) = 0;

  /** Sets the local display name. It is stored, and changes the friend code. */
  virtual void SetDisplayName(const std::string& name) = 0;

  /**
   * Asks a player to be friends.
   *
   * @param code A friend code or a peer id.
   * @return False when the text is neither.
   */
  virtual bool SendFriendRequest(const std::string& code) = 0;

  virtual void AcceptFriendRequest(const std::string& peer_id) = 0;
  virtual void DismissFriendRequest(const std::string& peer_id) = 0;
  virtual void RemoveFriend(const std::string& peer_id) = 0;

  /** Invites a friend to the current session. Without a session it does nothing. */
  virtual void InviteFriend(const std::string& peer_id) = 0;

  virtual void AcceptInvite(const std::string& peer_id) = 0;
  virtual void DeclineInvite(const std::string& peer_id) = 0;

  /**
   * Switches where System Link goes, while the title runs.
   *
   * @param over_wan True for RexNet, and the shard that carries it is enabled. False for the
   *        local network only.
   */
  virtual void SetSyslink(bool over_wan) = 0;
};

}  // namespace rex::ui
