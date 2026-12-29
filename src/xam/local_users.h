/**
 * @file        xam/local_users.h
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <atomic>

#include <rex/xam/local_users.h>

namespace rex::kernel {
class INotificationBroadcaster;
}  // namespace rex::kernel

namespace rex::xam {

class UserProfile;

class LocalUsers final : public ILocalUsers {
 public:
  /**
   * @param profile The profile the users share. It outlives this object.
   * @param notifier Tells the title about a change. It outlives this object.
   */
  LocalUsers(const UserProfile& profile, kernel::INotificationBroadcaster& notifier);

  [[nodiscard]] bool IsSignedIn(u32 user_index) const override;
  [[nodiscard]] u64 GetXUID(u32 user_index) const override;
  [[nodiscard]] u32 GetSigninState(u32 user_index) const override;
  [[nodiscard]] std::optional<u32> FindUser(u64 xuid) const override;
  bool SignIn(u32 user_index) override;
  bool SignOut(u32 user_index) override;
  [[nodiscard]] u32 GetOnlineUser() const override;
  bool SetOnlineUser(u32 user_index) override;

  /**
   * Signs a user in without telling the title, for a caller that does so later.
   *
   * @return False when nothing changed.
   */
  bool SignInQuietly(u32 user_index);

 private:
  void NotifyChange();

  const UserProfile& profile_;
  kernel::INotificationBroadcaster& notifier_;
  std::atomic<u32> signed_in_{1}; /**< One bit for each signed-in user. */
  std::atomic<u32> online_user_{0};
};

}  // namespace rex::xam
