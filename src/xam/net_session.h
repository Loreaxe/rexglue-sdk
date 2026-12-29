/**
 * @file        xam/net_session.h
 * @brief       What a title told the network calls and what it was told about its connection
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <array>
#include <atomic>
#include <mutex>
#include <optional>

#include <rex/types.h>
#include <rex/utility.h>

namespace rex::xam {

/** The network state of one title. */
class NetSession : public NonCopyable {
 public:
  using SessionID = std::array<u8, 8>; /**< The bytes of an XNKID. */

  /** The port of XNetSetSystemLinkPort as the title wrote it, 0 until then. */
  std::atomic<u32> system_link_port{0};

  /** Keeps the session whose key the title registered. */
  void SetRegistered(const SessionID& id) {
    std::lock_guard lock(mutex_);
    registered_ = id;
  }

  std::optional<SessionID> GetRegistered() const {
    std::lock_guard lock(mutex_);
    return registered_;
  }

  /** The notifications a new listener may have missed. */
  struct Missed {
    bool signin = false;
    bool connection = false;
  };

  /**
   * Notes a new listener.
   *
   * A sign in is announced once, when it happens, and a listener that comes later never hears of
   * it. The first listener for each kind is therefore told afterwards, and only the first: these
   * notifications mean that something changed, and a title that gets one again in the middle of a
   * session ends that session.
   *
   * @param mask The notification areas of the listener.
   * @param online True while the player is signed in to the online service.
   * @return What to announce now.
   */
  Missed AddListener(u64 mask, bool online) {
    std::lock_guard lock(mutex_);
    const bool signin = (mask & 0x1) != 0;
    const bool connection = (mask & 0x2) != 0;
    has_listener_.signin |= signin;
    has_listener_.connection |= connection;
    Missed missed;
    if (online) {
      missed.signin = signin && !announced_.signin;
      missed.connection = connection && !announced_.connection;
      announced_.signin |= signin;
      announced_.connection |= connection;
    }
    return missed;
  }

  /** Notes that the sign in is announced now, which every listener so far hears. */
  void AnnounceOnline() {
    std::lock_guard lock(mutex_);
    announced_ = has_listener_;
  }

 private:
  mutable std::mutex mutex_;
  std::optional<SessionID> registered_;
  Missed has_listener_;
  Missed announced_;
};

}  // namespace rex::xam
