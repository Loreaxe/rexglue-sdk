/**
 * @file        rex/xam/local_users.h
 * @brief       The users signed in at this console
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <optional>

#include <rex/types.h>
#include <rex/utility.h>

namespace rex::xam {

/**
 * The users of a title. They share the one profile, so they have the same name, settings and
 * saves, and each has an XUID of its own. User 0 is always signed in. Any thread.
 */
class ILocalUsers : public NonCopyable {
 public:
  static constexpr u32 kMaxUsers = 4;

  virtual ~ILocalUsers() = default;

  [[nodiscard]] virtual bool IsSignedIn(u32 user_index) const = 0;

  /** Returns the XUID of a user, 0 when the user is not signed in. */
  [[nodiscard]] virtual u64 GetXUID(u32 user_index) const = 0;

  /**
   * Returns the state the title reads: 0 when the user is not signed in, the state of the profile
   * for the online user, and 1, signed in on this console only, for the others.
   */
  [[nodiscard]] virtual u32 GetSigninState(u32 user_index) const = 0;

  /** Returns the signed-in user with an XUID, empty when it is a player elsewhere. */
  [[nodiscard]] virtual std::optional<u32> FindUser(u64 xuid) const = 0;

  /**
   * Signs a user in to the profile and tells the title.
   *
   * @param user_index User 1 to 3.
   * @return False when nothing changed.
   */
  virtual bool SignIn(u32 user_index) = 0;

  /**
   * Signs a user out and tells the title.
   *
   * @param user_index User 1 to 3.
   * @return False when nothing changed.
   */
  virtual bool SignOut(u32 user_index) = 0;

  /** Returns the user the online sign-in of the profile belongs to. User 0 at the start. */
  [[nodiscard]] virtual u32 GetOnlineUser() const = 0;

  /**
   * Gives the online sign-in of the profile to a user and tells the title. For a title that starts
   * its game with the user of any pad.
   *
   * @param user_index User 0 to 3.
   * @return False when nothing changed.
   */
  virtual bool SetOnlineUser(u32 user_index) = 0;
};

}  // namespace rex::xam
