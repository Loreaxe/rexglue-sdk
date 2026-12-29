/**
 * @file        xam/xam_friends.cpp
 * @brief       Friends enumerator, filled from the friends of RexNet
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "xam/xam_friends.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>
#include <string>
#include <utility>

#include <rex/logging/log_category.h>
#include <rex/memory/mapped_ptr.h>
#include <rex/ppc/hook.h>

#include "xam/categories.h"
#include "xam/enumerator_object.h"
#include "xam/xam_bodies.h"
#include "xam/xam_state.h"

#if REXGLUE_ENABLE_REXNET
#include <rex/net/rexnet.h>
#endif

namespace rex::xam {

namespace {

/**
 * Guest layout of a friend, as the early XDK has it. The later one has the rich presence before the
 * session. The XUID is in two halves, since the size is no multiple of 8.
 */
struct X_ONLINE_FRIEND {
  be_u32 xuid_high;
  be_u32 xuid_low;
  char gamertag[16];
  be_u32 state;
  u8 session_id[8];
  be_u32 title_id;
  be_u16 rich_presence[64];
  be_u32 rich_presence_length; /**< In characters. */
  be_u32 user_time[2];
  u8 invite_session_id[8];
  be_u32 invite_time[2];
};
REX_STATIC_ASSERT_SIZE(X_ONLINE_FRIEND, 0xC4);
static_assert(offsetof(X_ONLINE_FRIEND, state) == 0x18);
static_assert(offsetof(X_ONLINE_FRIEND, session_id) == 0x1C);
static_assert(offsetof(X_ONLINE_FRIEND, title_id) == 0x24);

constexpr u32 kMaxFriends = 100;

#if REXGLUE_ENABLE_REXNET
constexpr u32 kFriendOnline = 0x01;
constexpr u32 kFriendPlaying = 0x02;
constexpr u32 kFriendJoinable = 0x10;

void AppendFriend(StaticItemList& items, const RexNetPeerId& peer, const std::string& name,
                  bool online, u32 title_id, const std::array<u8, 16>* session_id) {
  auto* item = items.Append<X_ONLINE_FRIEND>();
  const u64 xuid = net::RexNet::XuidFromPeer(peer);
  item->xuid_high = static_cast<u32>(xuid >> 32);
  item->xuid_low = static_cast<u32>(xuid);
  std::memcpy(item->gamertag, name.data(), std::min(name.size(), sizeof(item->gamertag) - 1));
  u32 state = online ? kFriendOnline : 0;
  if (title_id) {
    state |= kFriendPlaying;
    item->title_id = title_id;
  }
  if (session_id) {
    state |= kFriendJoinable;
    std::memcpy(item->session_id, session_id->data(), sizeof(item->session_id));
  }
  item->state = state;
}

/** Adds the friends, then the other players of the shard when the title shows them as friends. */
void AppendFriends(StaticItemList& items, u32 starting_index, u32 max_count) {
  auto* rexnet = net::RexNet::shared();
  if (!rexnet) {
    return;
  }
  const auto friends = rexnet->SnapshotFriends();
  for (size_t i = starting_index; i < friends.size() && items.GetItemCount() < max_count; ++i) {
    const net::RexNet::FriendInfo& info = friends[i];
    AppendFriend(
        items, info.peer,
        info.display_name.empty() ? net::RexNet::PeerIdString(info.peer) : info.display_name,
        info.online, info.title_id, info.has_session ? &info.session_id : nullptr);
  }
  const net::GameConfig config = rexnet->game_config();
  if (!config.shard_surface_as_friends) {
    return;
  }
  for (const net::RexNet::ShardMember& member : rexnet->SnapshotShardMembers()) {
    if (items.GetItemCount() >= max_count) {
      break;
    }
    if (!member.is_friend) {
      AppendFriend(items, member.peer, member.display_name, true, config.advertised_title_id,
                   member.has_session ? &member.session_id : nullptr);
    }
  }
}
#endif

}  // namespace

kernel::X_RESULT CreateFriendsEnumerator(u32 user_index, u32 starting_index, u32 max_count,
                                         u32& buffer_size, kernel::X_HANDLE& handle) {
  if (max_count == 0 || max_count > kMaxFriends || starting_index >= kMaxFriends) {
    return kernel::X_ERROR_INVALID_PARAMETER;
  }
  buffer_size = static_cast<u32>(sizeof(X_ONLINE_FRIEND)) * max_count;
  StaticItemList items(max_count, sizeof(X_ONLINE_FRIEND));
#if REXGLUE_ENABLE_REXNET
  AppendFriends(items, starting_index, max_count);
#endif
  REXXAM_DEBUG("XFriendsCreateEnumerator({}, {}, {}): {} friends", user_index, starting_index,
               max_count, items.GetItemCount());
  const auto status = CreateEnumerator(
      &handle, EnumeratorInit{user_index, 0xFA, 0x58021, 0x58022, 0},
      EnumeratorObject(max_count, sizeof(X_ONLINE_FRIEND),
                       [items = std::move(items)]([[maybe_unused]] u32 buffer_ptr, u8* buffer_data,
                                                  u32* written_count) mutable {
                         return items.Write(buffer_data, written_count);
                       }));
  if (status == kernel::X_STATUS_NO_MEMORY) {
    return kernel::X_ERROR_NOT_ENOUGH_MEMORY;
  }
  return kernel::XFAILED(status) ? kernel::X_ERROR_FUNCTION_FAILED : kernel::X_ERROR_SUCCESS;
}

u32 XFriendsCreateEnumerator_entry(u32 user_index, u32 starting_index, u32 max_count,
                                   MappedU32 buffer_size_ptr, MappedU32 handle_ptr) {
  if (!handle_ptr) {
    return kernel::X_ERROR_INVALID_PARAMETER;
  }
  u32 buffer_size = 0;
  kernel::X_HANDLE handle = kernel::kXInvalidHandleValue;
  const auto result =
      CreateFriendsEnumerator(user_index, starting_index, max_count, buffer_size, handle);
  if (buffer_size_ptr) {
    *buffer_size_ptr = buffer_size;
  }
  if (result == kernel::X_ERROR_SUCCESS) {
    *handle_ptr = handle;
  }
  return result;
}

}  // namespace rex::xam

REX_XAM_BODY(__imp__XFriendsCreateEnumerator, rex::xam::XFriendsCreateEnumerator_entry)
