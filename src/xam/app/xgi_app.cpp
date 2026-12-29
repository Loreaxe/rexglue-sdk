/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2021 Ben Vanik. All rights reserved.                             *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 *
 * @modified    Tom Clay, 2026 - Adapted for ReXGlue runtime
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cstring>
#include <optional>
#include <random>
#include <thread>
#include <utility>
#include <vector>

#include "xam/app/xam_apps.h"
#include <rex/logging/log_category.h>
#include "xam/categories.h"
#include <rex/kernel/heap.h>
#include <rex/kernel/thread_registry.h>
#include <rex/kernel/title_runtime.h>
#include <rex/platform/thread.h>
#include <rex/xam/achievement_manager.h>
#include <rex/xam/app_manager.h>
#include <rex/xam/title_lifecycle.h>
#include "xam/stub_log.h"
#include "xam/xam_state.h"

#if REXGLUE_ENABLE_REXNET
#include <rex/net/rexnet.h>
#endif

namespace rex {
namespace xam {

using namespace rex::kernel;
namespace apps {
using namespace rex::kernel;

namespace {

/** The header of the results of a session search. */
struct X_SESSION_SEARCH_HEADER {
  be_u32 count;
  be_u32 results_ptr;
};
REX_STATIC_ASSERT_SIZE(X_SESSION_SEARCH_HEADER, 8);

#if REXGLUE_ENABLE_REXNET
struct X_SESSION_SEARCH_RESULT {
  u8 info[60]; /**< XSESSION_INFO. */
  be_u32 open_public_slots;
  be_u32 open_private_slots;
  be_u32 filled_public_slots;
  be_u32 filled_private_slots;
  be_u32 property_count;
  be_u32 context_count;
  be_u32 properties_ptr;
  be_u32 contexts_ptr;
};
REX_STATIC_ASSERT_SIZE(X_SESSION_SEARCH_RESULT, 92);

constexpr u32 kSessionCreateHost = 0x1;
constexpr u32 kSessionCreateUsesMatchmaking = 0x8;

using SessionResults = std::vector<net::RexNet::SessionResult>;

/**
 * Writes the results of a session search.
 *
 * @param results_ptr The guest buffer.
 * @param buffer_size The size of the buffer.
 * @param max_count The results the title wants.
 * @return The bytes written.
 */
u32 StoreSearchResults(const memory::GuestMembase& membase, u32 results_ptr, u32 buffer_size,
                       u32 max_count, const SessionResults& results) {
  auto* rexnet = net::RexNet::shared();
  if (!rexnet || !results_ptr || buffer_size < sizeof(X_SESSION_SEARCH_HEADER)) {
    return 0;
  }
  const size_t capacity =
      (buffer_size - sizeof(X_SESSION_SEARCH_HEADER)) / sizeof(X_SESSION_SEARCH_RESULT);
  const u32 count = static_cast<u32>(std::min({results.size(), size_t{max_count}, capacity}));
  const u32 first = results_ptr + u32{sizeof(X_SESSION_SEARCH_HEADER)};
  auto* header = membase.TranslateVirtual<X_SESSION_SEARCH_HEADER*>(results_ptr);
  header->count = count;
  header->results_ptr = count ? first : 0;
  auto* entries = membase.TranslateVirtual<X_SESSION_SEARCH_RESULT*>(first);
  for (u32 i = 0; i < count; ++i) {
    const net::RexNet::SessionResult& result = results[i];
    X_SESSION_SEARCH_RESULT& entry = entries[i];
    std::memset(&entry, 0, sizeof(entry));
    u8 key[20];
    net::RexNet::OnlineKey(result.host, key);
    net::RexNet::FillGuestSessionInfo(entry.info, result.session_id,
                                      rexnet->VipFromOnlineKey(key).value_or(0), result.host);
    entry.open_public_slots = result.slots_open;
    entry.filled_public_slots =
        result.slots_total > result.slots_open ? result.slots_total - result.slots_open : 0;
  }
  return static_cast<u32>(sizeof(X_SESSION_SEARCH_HEADER) +
                          count * sizeof(X_SESSION_SEARCH_RESULT));
}

/**
 * Finds the session of an ID, which is one of a friend, the one of an accepted invitation or the
 * own.
 *
 * @param id The 8 bytes of the ID.
 */
SessionResults FindSession(net::RexNet& rexnet, const u8* id) {
  net::RexNet::SessionResult result;
  // The host counts its players itself and refuses one too many. A title joins a session that has
  // an open slot.
  result.slots_total = 2;
  result.slots_open = 1;
  // The invitation has the session it was sent for, and the presence of the host may already have
  // another.
  if (const auto found = rexnet.FindFriendSessionByXnkid(id)) {
    result.host = found->first;
    result.session_id = found->second;
  } else if (const auto invite = rexnet.accepted_invite();
             invite && std::memcmp(invite->session_id.data(), id, 8) == 0) {
    result.host = invite->host;
    result.session_id = invite->session_id;
  } else if (const auto own = rexnet.current_session_id();
             own && std::memcmp(own->data(), id, 8) == 0) {
    result.host = rexnet.local_peer_id();
    result.session_id = *own;
  } else {
    return {};
  }
  return {result};
}

/**
 * Collects the sessions that answer a search, for up to 2.5 seconds.
 *
 * @param wanted The count that ends the search early.
 */
SessionResults CollectSessions(u32 wanted) {
  SessionResults results;
  for (int i = 0; i < 25; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    auto* rexnet = net::RexNet::shared();
    if (!rexnet) {
      break;
    }
    for (net::RexNet::SessionResult& result : rexnet->TakeSessionResults()) {
      // Without an ID it is only listed, and this player needs an invitation to join it.
      if (result.session_id != std::array<u8, 16>{}) {
        results.push_back(std::move(result));
      }
    }
    if (results.size() >= wanted) {
      break;
    }
  }
  return results;
}
#endif

}  // namespace

XGIApp::XGIApp(const XAMKernelInterfaces& title, rex::xam::IAchievementManager& achievements)
    : rex::xam::XAMApplet(title, 0xFB), achievements_(achievements) {}

kernel::X_HRESULT XGIApp::DispatchMessageAsync(u32 message, u32 buffer_ptr, u32 buffer_length,
                                               u32 overlapped_ptr, bool& deferred) {
#if REXGLUE_ENABLE_REXNET
  constexpr u32 kSessionSearch = 0x000B0016;
  constexpr u32 kSessionSearchEx = 0x000B001C;
  if (auto* rexnet = net::RexNet::shared();
      rexnet && overlapped_ptr && (message == kSessionSearch || message == kSessionSearchEx)) {
    // Both messages begin with the same fields.
    const auto* args = membase_.TranslateVirtual<const be_u32*>(buffer_ptr);
    const u32 wanted = args[2];
    const u32 results_size = args[6];
    const u32 results_ptr = args[7];
    rexnet->SessionSearch();
    CurrentTitle().overlapped_dispatcher.CompleteDeferred(
        overlapped_ptr,
        rex::MoveOnlyFunction<kernel::CompletionOptions()>(
            [membase = membase_, wanted, results_size, results_ptr] {
              const SessionResults results = CollectSessions(wanted);
              const u32 length =
                  StoreSearchResults(membase, results_ptr, results_size, wanted, results);
              REXXAM_INFO("XSessionSearch: {} sessions", results.size());
              return kernel::CompletionOptions{.result = kernel::X_ERROR_SUCCESS,
                                               .extended_error = kernel::X_ERROR_SUCCESS,
                                               .length = length};
            }));
    deferred = true;
    return kernel::X_ERROR_IO_PENDING;
  }
#endif
  return XAMApplet::DispatchMessageAsync(message, buffer_ptr, buffer_length, overlapped_ptr,
                                         deferred);
}

kernel::X_HRESULT XGIApp::DispatchMessageSync(u32 message, u32 buffer_ptr, u32 buffer_length) {
  switch (message) {
    case 0x000B0006: {
      REX_ASSERT(!buffer_length || buffer_length == 24);
      struct {
        be_u32 user_index;
        u8 pad_04[12];
        be_u32 context_id;
        be_u32 context_value;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 24);
      u32 user_index = args->user_index;
      u32 context_id = args->context_id;
      u32 context_value = args->context_value;
      REXXAM_DEBUG("XGIUserSetContextEx({:08X}, {:08X}, {:08X})", user_index, context_id,
                   context_value);
#if REXGLUE_ENABLE_REXNET
      if (auto* rexnet = net::RexNet::shared()) {
        rexnet->OnGuestContext(context_id, context_value);
      }
#endif
      return kernel::X_E_SUCCESS;
    }
    case 0x000B0007: {
      struct {
        be_u32 user_index;
        u8 pad_04[12];
        be_u32 property_id;
        be_u32 value_size;
        be_u32 value_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 28);
      u32 user_index = args->user_index;
      u32 property_id = args->property_id;
      u32 value_size = args->value_size;
      u32 value_ptr = args->value_ptr;
      REXXAM_DEBUG("XGIUserSetPropertyEx({:08X}, {:08X}, {}, {:08X})", user_index, property_id,
                   value_size, value_ptr);
#if REXGLUE_ENABLE_REXNET
      if (auto* rexnet = net::RexNet::shared(); rexnet && value_ptr && value_size) {
        rexnet->OnGuestProperty(property_id, membase_.TranslateVirtual(value_ptr), value_size);
      }
#endif
      return kernel::X_E_SUCCESS;
    }
    case 0x000B0008: {
      struct {
        be_u32 count;
        be_u32 achievements_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 8);
      u32 raw0 = buffer_length >= 4 ? u32{args->count} : 0;
      u32 raw4 = buffer_length >= 8 ? u32{args->achievements_ptr} : 0;
      REXXAM_DEBUG("XGIUserWriteAchievements called: buf_len={} raw[0]={:08X} raw[4]={:08X}",
                   buffer_length, raw0, raw4);

      REX_ASSERT(!buffer_length || buffer_length == 8);
      u32 achievement_count = raw0;
      u32 achievements_ptr = raw4;

      struct Entry {
        be_u32 user_index;
        be_u32 id;
      };
      REX_STATIC_ASSERT_SIZE(Entry, 8);
      static_assert(offsetof(Entry, id) == 4);
      constexpr u32 kMaxAchievements = 1000;

      if (achievements_ptr && achievement_count > 0) {
        if (achievement_count > kMaxAchievements) {
          REXXAM_WARN("XGIUserWriteAchievements: count={} unreasonable, ignoring",
                      achievement_count);
          return kernel::X_E_FAIL;
        }
        u32 span_end = achievements_ptr + achievement_count * sizeof(Entry) - 1;
        if (!title_.heap.IsAddressMapped(achievements_ptr) ||
            !title_.heap.IsAddressMapped(span_end)) {
          REXXAM_WARN("XGIUserWriteAchievements: ptr {:08X} OOB", achievements_ptr);
          return kernel::X_E_FAIL;
        }
        const auto* entries = membase_.TranslateVirtual<const Entry*>(achievements_ptr);
        for (u32 i = 0; i < achievement_count; ++i) {
          u32 id = entries[i].id;
          REXXAM_DEBUG("XGIUserWriteAchievements: id={} ({})", id, i);
          achievements_.UnlockForUser(entries[i].user_index, id);
        }
      } else {
        REXXAM_DEBUG("XGIUserWriteAchievements: skipped (count={} ptr={:08X})", achievement_count,
                     achievements_ptr);
      }
      return kernel::X_E_SUCCESS;
    }
    case 0x000B0010: {
      REX_ASSERT(!buffer_length || buffer_length == 28);
      struct {
        be_u32 session_ptr;
        be_u32 flags;
        be_u32 num_slots_public;
        be_u32 num_slots_private;
        be_u32 user_xuid;
        be_u32 session_info_ptr;
        be_u32 nonce_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 28);
      u32 session_ptr = args->session_ptr;
      u32 flags = args->flags;
      u32 num_slots_public = args->num_slots_public;
      u32 num_slots_private = args->num_slots_private;
      u32 user_xuid = args->user_xuid;
      u32 session_info_ptr = args->session_info_ptr;
      u32 nonce_ptr = args->nonce_ptr;

      REXXAM_DEBUG(
          "XGISessionCreate({:08X}, {:08X}, {}, {}, {:08X}, {:08X}, "
          "{:08X})",
          session_ptr, flags, num_slots_public, num_slots_private, user_xuid, session_info_ptr,
          nonce_ptr);
#if REXGLUE_ENABLE_REXNET
      if (auto* rexnet = net::RexNet::shared()) {
        // A player who joins has the information of the session from the search or the invitation.
        if ((flags & kSessionCreateHost) && session_info_ptr) {
          const auto slots =
              static_cast<u8>(std::min<u64>(u64{num_slots_public} + num_slots_private, 255));
          const auto session_id =
              rexnet->SessionCreate((flags & kSessionCreateUsesMatchmaking) != 0, slots, slots);
          net::RexNet::FillGuestSessionInfo(membase_.TranslateVirtual(session_info_ptr), session_id,
                                            net::RexNet::kLocalVip, rexnet->local_peer_id());
        }
        if (nonce_ptr) {
          std::random_device random;
          memory::store<be_u64>(membase_.TranslateVirtual(nonce_ptr),
                                (u64{random()} << 32) | random());
        }
      }
#endif
      return kernel::X_E_SUCCESS;
    }
    case 0x000B0011: {
      REX_ASSERT(!buffer_length || buffer_length == 16);

#pragma pack(push, 4)
      struct {
        be_u32 obj_ptr;
        be_u32 flags;
        be_u64 session_nonce;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
#pragma pack(pop)
      REX_STATIC_ASSERT_SIZE(decltype(*args), 16);
      u32 obj_ptr = args->obj_ptr;
      u32 flags = args->flags;
      u64 session_nonce = args->session_nonce;

      REXXAM_DEBUG("XGISessionDelete({:08X}, {:08X}, {:016X})", obj_ptr, flags, session_nonce);

#if REXGLUE_ENABLE_REXNET
      if (auto* rexnet = net::RexNet::shared()) {
        rexnet->SessionDelete();
      }
#endif
      return kernel::X_E_SUCCESS;
    }
    case 0x000B0012: {
      REX_ASSERT(!buffer_length || buffer_length == 20);
      struct {
        be_u32 session_ptr;
        be_u32 user_count;
        be_u32 xuid_array_ptr;
        be_u32 user_index_array;
        be_u32 private_slots_array;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 20);
      u32 session_ptr = args->session_ptr;
      u32 user_count = args->user_count;
      u32 xuid_array_ptr = args->xuid_array_ptr;
      u32 user_index_array = args->user_index_array;
      u32 private_slots_array = args->private_slots_array;
      bool is_local = xuid_array_ptr == 0;

      REXXAM_DEBUG("{}({:08X}, {}, {}, {:08X}, {:08X})",
                   is_local ? "XGISessionJoinLocal" : "XGISessionJoinRemote", session_ptr,
                   user_count, xuid_array_ptr, user_index_array, private_slots_array);
      return kernel::X_E_SUCCESS;
    }
    case 0x000B0013: {
      struct {
        be_u32 session_ptr;
        be_u32 user_count;
        be_u32 xuid_array_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REXXAM_DEBUG("{}({:08X}, {})",
                   args->xuid_array_ptr == 0 ? "XGISessionLeaveLocal" : "XGISessionLeaveRemote",
                   u32{args->session_ptr}, u32{args->user_count});
      // A title gives the slot of the player back only when this succeeds, and a session whose
      // slots stay filled takes no one new.
      return kernel::X_E_SUCCESS;
    }
    case 0x000B0014: {
      REX_ASSERT(!buffer_length || buffer_length == 16);

#pragma pack(push, 4)
      struct {
        be_u32 obj_ptr;
        be_u32 flags;
        be_u64 session_nonce;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
#pragma pack(pop)
      REX_STATIC_ASSERT_SIZE(decltype(*args), 16);
      u32 obj_ptr = args->obj_ptr;
      u32 flags = args->flags;
      u64 session_nonce = args->session_nonce;

      REXXAM_DEBUG("XSessionStart({:08X}, {:08X}, {:016X})", obj_ptr, flags, session_nonce);

      return kernel::X_STATUS_SUCCESS;
    }
    case 0x000B0015: {
      REX_ASSERT(!buffer_length || buffer_length == 16);

#pragma pack(push, 4)
      struct {
        be_u32 obj_ptr;
        be_u32 flags;
        be_u64 session_nonce;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
#pragma pack(pop)
      REX_STATIC_ASSERT_SIZE(decltype(*args), 16);
      u32 obj_ptr = args->obj_ptr;
      u32 flags = args->flags;
      u64 session_nonce = args->session_nonce;

      REXXAM_DEBUG("XSessionEnd({:08X}, {:08X}, {:016X})", obj_ptr, flags, session_nonce);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0016: {
      REX_ASSERT(!buffer_length || buffer_length == 32);

      struct {
        be_u32 proc_index;
        be_u32 user_index;
        be_u32 num_results;
        be_u16 num_props;
        be_u16 num_ctx;
        be_u32 props_ptr;
        be_u32 ctx_ptr;
        be_u32 results_buffer_size;
        be_u32 search_results_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 32);
      u32 proc_index = args->proc_index;
      u32 user_index = args->user_index;
      u32 num_results = args->num_results;
      u16 num_props = args->num_props;
      u16 num_ctx = args->num_ctx;
      u32 props_ptr = args->props_ptr;
      u32 ctx_ptr = args->ctx_ptr;
      u32 results_buffer_size = args->results_buffer_size;
      u32 search_results_ptr = args->search_results_ptr;

      REXXAM_DEBUG("XSessionSearch({}, {}, {}, {}, {}, {:08X}, {:08X}, {}, {:08X})", proc_index,
                   user_index, num_results, num_props, num_ctx, props_ptr, ctx_ptr,
                   results_buffer_size, search_results_ptr);
      return kernel::X_E_SUCCESS;
    }
    case 0x000B0018: {
      REX_ASSERT(!buffer_length || buffer_length == 16);

      struct {
        be_u32 obj_ptr;
        be_u32 flags;
        be_u32 max_public_slots;
        be_u16 max_private_slots;
        u8 pad_0e[2];
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 16);
      u32 obj_ptr = args->obj_ptr;
      u32 flags = args->flags;
      u32 max_public_slots = args->max_public_slots;
      u16 max_private_slots = args->max_private_slots;

      REXXAM_DEBUG("XSessionModify({:08X}, {:08X}, {:08X}, {:08X})", obj_ptr, flags,
                   max_public_slots, max_private_slots);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B001C: {
      REX_ASSERT(!buffer_length || buffer_length == 36);

      struct {
        be_u32 proc_index;
        be_u32 user_index;
        be_u32 num_results;
        be_u16 num_props;
        be_u16 num_ctx;
        be_u32 props_ptr;
        be_u32 ctx_ptr;
        be_u32 results_buffer_size;
        be_u32 search_results_ptr;
        be_u32 num_users;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 36);
      u32 proc_index = args->proc_index;
      u32 user_index = args->user_index;
      u32 num_results = args->num_results;
      u16 num_props = args->num_props;
      u16 num_ctx = args->num_ctx;
      u32 props_ptr = args->props_ptr;
      u32 ctx_ptr = args->ctx_ptr;
      u32 results_buffer_size = args->results_buffer_size;
      u32 search_results_ptr = args->search_results_ptr;
      u32 num_users = args->num_users;

      REXXAM_DEBUG("XSessionSearchEx({}, {}, {}, {}, {}, {:08X}, {:08X}, {}, {:08X}, {})",
                   proc_index, user_index, num_results, num_props, num_ctx, props_ptr, ctx_ptr,
                   results_buffer_size, search_results_ptr, num_users);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B001D: {
      REX_ASSERT(!buffer_length || buffer_length == 24);

      struct {
        be_u32 obj_ptr;
        be_u32 details_buffer_size;
        be_u32 session_details_ptr;
        be_u32 reserved1;
        be_u32 reserved2;
        be_u32 reserved3;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 24);
      u32 obj_ptr = args->obj_ptr;
      u32 details_buffer_size = args->details_buffer_size;
      u32 session_details_ptr = args->session_details_ptr;
      u32 reserved1 = args->reserved1;
      u32 reserved2 = args->reserved2;
      u32 reserved3 = args->reserved3;

      REXXAM_DEBUG("XSessionGetDetails({:08X}, {}, {:08X}, {}, {}, {})", obj_ptr,
                   details_buffer_size, session_details_ptr, reserved1, reserved2, reserved3);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B001E: {
      REX_ASSERT(!buffer_length || buffer_length == 24);

      struct {
        be_u32 obj_ptr;
        be_u32 session_info_ptr;
        be_u32 user_index;
        be_u32 reserved1;
        be_u32 reserved2;
        be_u32 reserved3;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 24);
      u32 obj_ptr = args->obj_ptr;
      u32 session_info_ptr = args->session_info_ptr;
      u32 user_index = args->user_index;
      u32 reserved1 = args->reserved1;
      u32 reserved2 = args->reserved2;
      u32 reserved3 = args->reserved3;

      REXXAM_DEBUG("XSessionMigrateHost({:08X}, {:08X}, {}, {}, {}, {})", obj_ptr, session_info_ptr,
                   user_index, reserved1, reserved2, reserved3);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0019: {
      REX_ASSERT(!buffer_length || buffer_length == 8);

      struct {
        be_u32 user_index;
        be_u32 session_info_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 8);
      u32 user_index = args->user_index;
      u32 session_info_ptr = args->session_info_ptr;

      REX_XAM_STUB("XSessionGetInvitationData({}, {:08X})", user_index, session_info_ptr);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B001A: {
      REX_ASSERT(!buffer_length || buffer_length == 28);

#pragma pack(push, 4)
      struct {
        be_u32 obj_ptr;
        be_u32 flags;
        be_u64 session_nonce;
        be_u32 session_duration_sec;
        be_u32 results_buffer_size;
        be_u32 results_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
#pragma pack(pop)
      REX_STATIC_ASSERT_SIZE(decltype(*args), 28);
      u32 obj_ptr = args->obj_ptr;
      u32 flags = args->flags;
      u64 session_nonce = args->session_nonce;
      u32 session_duration_sec = args->session_duration_sec;
      u32 results_buffer_size = args->results_buffer_size;
      u32 results_ptr = args->results_ptr;

      REXXAM_DEBUG("XSessionArbitrationRegister({:08X}, {:08X}, {:016X}, {:08X}, {:08X}, {:08X})",
                   obj_ptr, flags, session_nonce, session_duration_sec, results_buffer_size,
                   results_ptr);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B001B: {
      struct {
        be_u32 user_index;
        u8 session_id[8]; /**< The XNKID itself, which the title passes by value. */
        be_u32 results_buffer_size;
        be_u32 search_results_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 20);
      const u32 user_index = args->user_index;
      const u32 results_buffer_size = args->results_buffer_size;
      const u32 search_results_ptr = args->search_results_ptr;
      REXXAM_DEBUG("XSessionSearchByID({}, {:016X}, {}, {:08X})", user_index,
                   u64{memory::load<be_u64>(args->session_id)}, results_buffer_size,
                   search_results_ptr);
      if (!search_results_ptr || results_buffer_size < sizeof(X_SESSION_SEARCH_HEADER)) {
        return kernel::X_E_SUCCESS;
      }
#if REXGLUE_ENABLE_REXNET
      if (auto* rexnet = net::RexNet::shared()) {
        const SessionResults results = FindSession(*rexnet, args->session_id);
        StoreSearchResults(membase_, search_results_ptr, results_buffer_size, 1, results);
        REXXAM_INFO("XSessionSearchByID: {}", results.empty() ? "no session" : "found");
        return kernel::X_E_SUCCESS;
      }
#endif
      auto* header = membase_.TranslateVirtual<X_SESSION_SEARCH_HEADER*>(search_results_ptr);
      header->count = 0;
      header->results_ptr = 0;
      return kernel::X_E_SUCCESS;
    }
    case 0x000B001F: {
      REX_ASSERT(!buffer_length || buffer_length == 24);

      struct {
        be_u32 obj_ptr;
        be_u32 array_count;
        be_u32 xuid_array_ptr;
        be_u32 reserved1;
        be_u32 reserved2;
        be_u32 reserved3;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 24);
      u32 obj_ptr = args->obj_ptr;
      u32 array_count = args->array_count;
      u32 xuid_array_ptr = args->xuid_array_ptr;
      u32 reserved1 = args->reserved1;
      u32 reserved2 = args->reserved2;
      u32 reserved3 = args->reserved3;

      REXXAM_DEBUG("XSessionModifySkill({:08X}, {}, {:08X}, {}, {}, {})", obj_ptr, array_count,
                   xuid_array_ptr, reserved1, reserved2, reserved3);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0020: {
      REX_ASSERT(!buffer_length || buffer_length == 8);

      struct {
        be_u32 user_index;
        be_u32 view_id;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 8);
      u32 user_index = args->user_index;
      u32 view_id = args->view_id;

      REXXAM_DEBUG("XUserResetStatsView({:08X}, {})", user_index, view_id);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0021: {
      REX_ASSERT(!buffer_length || buffer_length == 28);

      struct {
        be_u32 title_id;
        be_u32 xuids_count;
        be_u32 xuids_ptr;
        be_u32 specs_count;
        be_u32 specs_ptr;
        be_u32 results_size;
        be_u32 results_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 28);
      u32 title_id = args->title_id;
      u32 xuids_count = args->xuids_count;
      u32 xuids_ptr = args->xuids_ptr;
      u32 specs_count = args->specs_count;
      u32 specs_ptr = args->specs_ptr;
      u32 results_size = args->results_size;
      u32 results_ptr = args->results_ptr;

      REXXAM_DEBUG("XUserReadStats({}, {}, {:08X}, {}, {:08X}, {}, {:08X})", title_id, xuids_count,
                   xuids_ptr, specs_count, specs_ptr, results_size, results_ptr);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0025: {
      // Titles pass more than one length.
#pragma pack(push, 4)
      struct {
        be_u32 obj_ptr;
        be_u64 xuid;
        be_u32 num_views;
        be_u32 views_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
#pragma pack(pop)
      REX_STATIC_ASSERT_SIZE(decltype(*args), 20);
      u32 obj_ptr = args->obj_ptr;
      u64 xuid = args->xuid;
      u32 num_views = args->num_views;
      u32 views_ptr = args->views_ptr;

      REXXAM_DEBUG("XSessionWriteStats({:08X}, {:016X}, {:08X}, {:08X})", obj_ptr, xuid, num_views,
                   views_ptr);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0026: {
      // Titles pass more than one length.
#pragma pack(push, 4)
      struct {
        be_u32 obj_ptr;
        be_u64 xuid;
        be_u32 num_views;
        be_u32 views_ptr;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
#pragma pack(pop)
      REX_STATIC_ASSERT_SIZE(decltype(*args), 20);
      u32 obj_ptr = args->obj_ptr;
      u64 xuid = args->xuid;
      u32 num_views = args->num_views;
      u32 views_ptr = args->views_ptr;

      REXXAM_DEBUG("XSessionFlushStats({:08X}, {:016X}, {:08X}, {:08X})", obj_ptr, xuid, num_views,
                   views_ptr);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0036: {
      // The message carries no buffer.
      REX_XAM_STUB("XInvalidateGamerTileCache");
      return kernel::X_E_FAIL;
    }
    case 0x000B003D: {
      REX_ASSERT(!buffer_length || buffer_length == 16);

      struct {
        be_u32 user_index;
        be_u32 anid_buffer_size;
        be_u32 anid_buffer_ptr;
        be_u32 block;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 16);
      u32 user_index = args->user_index;
      u32 anid_buffer_size = args->anid_buffer_size;
      u32 anid_buffer_ptr = args->anid_buffer_ptr;
      u32 block = args->block;

      REXXAM_DEBUG("XUserGetANID({:08X}, {:08X}, {:08X}, {:08X})", user_index, anid_buffer_size,
                   anid_buffer_ptr, block);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0041: {
      REX_ASSERT(!buffer_length || buffer_length == 32);
      struct {
        be_u32 user_index;
        u8 pad_04[12];
        be_u32 context_ptr;
        u8 pad_14[12];
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 32);
      struct Context {
        be_u32 id;
        be_u32 value;
      };
      REX_STATIC_ASSERT_SIZE(Context, 8);
      u32 user_index = args->user_index;
      u32 context_ptr = args->context_ptr;
      auto* context = context_ptr ? membase_.TranslateVirtual<Context*>(context_ptr) : nullptr;
      u32 context_id = context ? u32{context->id} : 0;
      REXXAM_DEBUG("XGIUserGetContext({:08X}, {:08X}, {:08X}))", user_index, context_ptr,
                   context_id);
      u32 value = 0;
      if (context) {
        context->value = value;
      }
      return kernel::X_E_FAIL;
    }
    case 0x000B0060: {
      REX_ASSERT(!buffer_length || buffer_length == 32);

      struct {
        be_u32 user_index;
        be_u32 num_session_ids;
        be_u32 session_ids_ptr;
        be_u32 results_buffer_size;
        be_u32 search_results_ptr;
        be_u32 reserved1;
        be_u32 reserved2;
        be_u32 reserved3;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 32);
      u32 user_index = args->user_index;
      u32 num_session_ids = args->num_session_ids;
      u32 session_ids_ptr = args->session_ids_ptr;
      u32 results_buffer_size = args->results_buffer_size;
      u32 search_results_ptr = args->search_results_ptr;
      u32 reserved1 = args->reserved1;
      u32 reserved2 = args->reserved2;
      u32 reserved3 = args->reserved3;

      REXXAM_DEBUG("XSessionSearchByIds({:08X}, {:08X}, {:08X}, {:08X}, {:08X}, {}, {}, {})",
                   user_index, num_session_ids, session_ids_ptr, results_buffer_size,
                   search_results_ptr, reserved1, reserved2, reserved3);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0065: {
      REX_ASSERT(!buffer_length || buffer_length == 52);

      struct {
        be_u32 proc_index;
        be_u32 user_index;
        be_u32 num_results;
        be_u16 num_weighted_properties;
        be_u16 num_weighted_contexts;
        be_u32 weighted_search_properties_ptr;
        be_u32 weighted_search_contexts_ptr;
        be_u16 num_props;
        be_u16 num_ctx;
        be_u32 non_weighted_search_properties_ptr;
        be_u32 non_weighted_search_contexts_ptr;
        be_u32 results_buffer_size;
        be_u32 search_results_ptr;
        be_u32 num_users;
        be_u32 weighted_search;
      }* args = membase_.TranslateVirtual<decltype(args)>(buffer_ptr);
      REX_STATIC_ASSERT_SIZE(decltype(*args), 52);
      u32 proc_index = args->proc_index;
      u32 user_index = args->user_index;
      u32 num_results = args->num_results;
      u16 num_weighted_properties = args->num_weighted_properties;
      u16 num_weighted_contexts = args->num_weighted_contexts;
      u32 weighted_search_properties_ptr = args->weighted_search_properties_ptr;
      u32 weighted_search_contexts_ptr = args->weighted_search_contexts_ptr;
      u16 num_props = args->num_props;
      u16 num_ctx = args->num_ctx;
      u32 non_weighted_search_properties_ptr = args->non_weighted_search_properties_ptr;
      u32 non_weighted_search_contexts_ptr = args->non_weighted_search_contexts_ptr;
      u32 results_buffer_size = args->results_buffer_size;
      u32 search_results_ptr = args->search_results_ptr;
      u32 num_users = args->num_users;
      u32 weighted_search = args->weighted_search;

      REXXAM_DEBUG(
          "XSessionSearchWeighted({:08X}, {:08X}, {:08X}, {}, {}, {:08X}, {:08X}, {}, {}, {:08X}, "
          "{:08X}, {:08X}, {:08X}, {:08X}, {:08X})",
          proc_index, user_index, num_results, num_weighted_properties, num_weighted_contexts,
          weighted_search_properties_ptr, weighted_search_contexts_ptr, num_props, num_ctx,
          non_weighted_search_properties_ptr, non_weighted_search_contexts_ptr, results_buffer_size,
          search_results_ptr, num_users, weighted_search);

      return kernel::X_E_SUCCESS;
    }
    case 0x000B0071: {
      REX_XAM_STUB("XGI 0x000B0071");
      return kernel::X_E_SUCCESS;
    }
    default:
      break;
  }
  REXXAM_FAIL(kernel::X_E_FAIL,
              "Unimplemented XGI message app={:08X}, msg={:08X}, arg1={:08X}, "
              "arg2={:08X}",
              GetAppID(), message, buffer_ptr, buffer_length);
}

}  // namespace apps

}  // namespace xam
}  // namespace rex
