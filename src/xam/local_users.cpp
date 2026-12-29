/**
 * @file        xam/local_users.cpp
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "xam/local_users.h"

#include <rex/kernel/object/notification_broadcaster.h>
#include <rex/logging/log_category.h>
#include <rex/xam/user_profile.h>

#include "xam/categories.h"

namespace rex::xam {

namespace {

// XN_SYS_SIGNINCHANGED
constexpr kernel::XNotificationID kSigninChanged = 0x0000000A;
constexpr u32 kSignedInLocally = 1;

}  // namespace

LocalUsers::LocalUsers(const UserProfile& profile, kernel::INotificationBroadcaster& notifier)
    : profile_(profile), notifier_(notifier) {}

bool LocalUsers::IsSignedIn(u32 user_index) const {
  return user_index < kMaxUsers && (signed_in_.load() & (1u << user_index)) != 0;
}

u64 LocalUsers::GetXUID(u32 user_index) const {
  // A title tells its users apart by XUID, and some find the user by the low half of it.
  return IsSignedIn(user_index) ? profile_.GetXUID() ^ static_cast<u64>(user_index) : 0;
}

u32 LocalUsers::GetSigninState(u32 user_index) const {
  if (!IsSignedIn(user_index)) {
    return 0;
  }
  return user_index == online_user_.load() ? profile_.GetSigninState() : kSignedInLocally;
}

std::optional<u32> LocalUsers::FindUser(u64 xuid) const {
  for (u32 user = 0; user < kMaxUsers; ++user) {
    if (IsSignedIn(user) && GetXUID(user) == xuid) {
      return user;
    }
  }
  return std::nullopt;
}

bool LocalUsers::SignIn(u32 user_index) {
  if (!SignInQuietly(user_index)) {
    return false;
  }
  NotifyChange();
  return true;
}

bool LocalUsers::SignInQuietly(u32 user_index) {
  if (user_index == 0 || user_index >= kMaxUsers) {
    return false;
  }
  const u32 bit = 1u << user_index;
  if ((signed_in_.fetch_or(bit) & bit) != 0) {
    return false;
  }
  REXXAM_INFO("user {} signed in to the profile", user_index);
  return true;
}

bool LocalUsers::SignOut(u32 user_index) {
  if (user_index == 0 || user_index >= kMaxUsers) {
    return false;
  }
  const u32 bit = 1u << user_index;
  if ((signed_in_.fetch_and(~bit) & bit) == 0) {
    return false;
  }
  REXXAM_INFO("user {} signed out", user_index);
  NotifyChange();
  return true;
}

u32 LocalUsers::GetOnlineUser() const {
  return online_user_.load();
}

bool LocalUsers::SetOnlineUser(u32 user_index) {
  if (user_index >= kMaxUsers || online_user_.exchange(user_index) == user_index) {
    return false;
  }
  REXXAM_INFO("the online sign-in of the profile is user {}'s", user_index);
  NotifyChange();
  return true;
}

void LocalUsers::NotifyChange() {
  notifier_.BroadcastNotification(kSigninChanged, 1);
}

}  // namespace rex::xam
