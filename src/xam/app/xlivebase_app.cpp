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

#include <cstddef>
#include <format>
#include <string>

#include "xam/app/xam_apps.h"
#include <rex/logging/log_category.h>
#include "xam/categories.h"
#include <rex/platform/thread.h>
#include <rex/kernel/heap.h>
#include <rex/xam/title_lifecycle.h>
#include "xam/stub_log.h"
#include "xam/xam_friends.h"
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

/** The arguments a call of the online library passes, each a guest pointer to the value. */
struct X_ARGUMENT_LIST {
  struct Entry {
    be_u32 type;
    u8 pad_04[8];
    be_u32 value; /**< The low half. The high one is not initialized. */
  };
  Entry entries[32];
  be_u32 count;
};
static_assert(offsetof(X_ARGUMENT_LIST, count) == 512);

/**
 * Reads the pointer of an argument.
 *
 * @param list_ptr The guest address of the list.
 * @return The guest address, 0 when the list has no such pointer.
 */
u32 GetPointerArgument(const XAMKernelInterfaces& title, u32 list_ptr, u32 index) {
  constexpr u32 kPointer = 4;
  if (!list_ptr || !title.heap.IsAddressMapped(list_ptr) ||
      !title.heap.IsAddressMapped(list_ptr + u32{sizeof(X_ARGUMENT_LIST)} - 1)) {
    return 0;
  }
  const auto* list = title.membase.TranslateVirtual<const X_ARGUMENT_LIST*>(list_ptr);
  if (index >= list->count || list->entries[index].type != kPointer) {
    return 0;
  }
  const u32 value = list->entries[index].value;
  return value && title.heap.IsAddressMapped(value) ? value : 0;
}

/** Creates the friends enumerator from (user index, first, count, buffer size out, handle out). */
kernel::X_HRESULT EnumerateFriends(const XAMKernelInterfaces& title, u32 list_ptr) {
  be_u32* args[5];
  for (u32 i = 0; i < 5; ++i) {
    const u32 address = GetPointerArgument(title, list_ptr, i);
    if (!address) {
      REXXAM_WARN("CXLiveFriends::Enumerate: argument {} is no pointer", i);
      return kernel::X_E_INVALIDARG;
    }
    args[i] = title.membase.TranslateVirtual<be_u32*>(address);
  }
  u32 buffer_size = 0;
  kernel::X_HANDLE handle = 0;
  const auto result = CreateFriendsEnumerator(*args[0], *args[1], *args[2], buffer_size, handle);
  *args[3] = buffer_size;
  if (result != kernel::X_ERROR_SUCCESS) {
    return kernel::XHRESULTFromWin32(result);
  }
  *args[4] = handle;
  return kernel::X_E_SUCCESS;
}

#if REXGLUE_ENABLE_REXNET
/** Guest layout of an accepted invitation. */
struct X_INVITE_INFO {
  be_u64 inviter;
  be_u64 invitee;
  be_u32 title_id; /**< A title ignores an invitation to another one. */
  u8 session_info[60];
  be_u32 from_game_invite;
};
static_assert(offsetof(X_INVITE_INFO, session_info) == 0x14);
static_assert(offsetof(X_INVITE_INFO, from_game_invite) == 0x50);

/** Writes the invitation the player accepted. The second argument points to it. */
kernel::X_HRESULT GetAcceptedInvite(const XAMKernelInterfaces& title, u32 list_ptr) {
  auto* rexnet = net::RexNet::shared();
  if (!rexnet) {
    return kernel::X_E_FAIL;
  }
  const auto invite = rexnet->accepted_invite();
  const u32 info_ptr = GetPointerArgument(title, list_ptr, 1);
  if (!invite || !info_ptr) {
    return kernel::X_E_FAIL;
  }
  auto* info = title.membase.TranslateVirtual<X_INVITE_INFO*>(info_ptr);
  info->inviter = net::RexNet::XuidFromPeer(invite->host);
  info->invitee = CurrentXAM().GetUserProfile().GetXUID();
  info->title_id = CurrentXAM().GetTitleID();
  net::RexNet::FillGuestSessionInfo(info->session_info, invite->session_id, invite->host_vip,
                                    invite->host);
  info->from_game_invite = 1;
  return kernel::X_E_SUCCESS;
}
#endif

/**
 * Builds the path of a file in the online storage. Titles only hand it back to the storage calls.
 *
 * @param args_ptr The guest address of the arguments.
 */
kernel::X_HRESULT BuildServerPath(const XAMKernelInterfaces& title, u32 args_ptr) {
  struct Args {
    be_u32 user_index;
    u8 pad_04[4];
    be_u64 xuid; /**< 0 for the player. */
    be_u32 facility;
    be_u32 facility_info_ptr;
    be_u32 facility_info_size;
    be_u32 item_name_ptr;
    be_u32 path_ptr;
    be_u32 length_ptr; /**< The characters of the buffer, then those of the path. */
  };
  REX_STATIC_ASSERT_SIZE(Args, 40);
  constexpr u32 kGameClip = 1;
  constexpr u32 kPerUserTitle = 3;
  constexpr u32 kMaxName = 255;
  const auto* args = title.membase.TranslateVirtual<const Args*>(args_ptr);
  if (!args->path_ptr || !args->length_ptr) {
    return kernel::X_E_INVALIDARG;
  }
  std::string name;
  if (args->item_name_ptr) {
    const auto* item = title.membase.TranslateVirtual<const be_u16*>(args->item_name_ptr);
    for (u32 i = 0; i < kMaxName && item[i] != 0; ++i) {
      const u16 character = item[i];
      name.push_back(character < 0x80 ? static_cast<char>(character) : '_');
    }
  }
  const u32 title_id = CurrentXAM().GetTitleID();
  std::string path;
  if (args->facility == kGameClip) {
    path = std::format("title/{:08X}/storage/clips/{}", title_id, name);
  } else if (args->facility == kPerUserTitle) {
    const u64 xuid = args->xuid ? u64{args->xuid} : CurrentXAM().GetUserProfile().GetXUID();
    path = std::format("user/{:016X}/title/{:08X}/storage/{}", xuid, title_id, name);
  } else {
    path = std::format("title/{:08X}/storage/{}", title_id, name);
  }
  auto* length = title.membase.TranslateVirtual<be_u32*>(args->length_ptr);
  const u32 capacity = *length;
  const u32 needed = static_cast<u32>(path.size()) + 1;
  *length = needed;
  if (capacity < needed) {
    return kernel::XHRESULTFromWin32(kernel::X_ERROR_INSUFFICIENT_BUFFER);
  }
  auto* out = title.membase.TranslateVirtual<be_u16*>(args->path_ptr);
  for (size_t i = 0; i < path.size(); ++i) {
    out[i] = static_cast<u8>(path[i]);
  }
  out[path.size()] = 0;
  return kernel::X_E_SUCCESS;
}

}  // namespace

XLiveBaseApp::XLiveBaseApp(const XAMKernelInterfaces& title) : rex::xam::XAMApplet(title, 0xFC) {}

kernel::X_HRESULT XLiveBaseApp::DispatchMessageSync(u32 message, u32 buffer_ptr,
                                                    u32 buffer_length) {
  auto buffer = membase_.TranslateVirtual(buffer_ptr);
  switch (message) {
    case 0x00058004: {
      REX_ASSERT(!buffer_length || buffer_length == 4);
      REXXAM_DEBUG("XLiveBaseGetLogonId({:08X})", buffer_ptr);
      memory::store<be_u32>(buffer + 0, 1);
      return kernel::X_E_SUCCESS;
    }
    case 0x00058006: {
      REX_ASSERT(!buffer_length || buffer_length == 4);
      REXXAM_DEBUG("XLiveBaseGetNatType({:08X})", buffer_ptr);
      // XONLINE_NAT_OPEN
      memory::store<be_u32>(buffer + 0, 1);
      return kernel::X_E_SUCCESS;
    }
    case 0x00058007: {
      // The buffer holds dwServiceId and a pServiceInfo pointer to XONLINE_SERVICE_INFO.
      REXXAM_DEBUG("CXLiveLogon::GetServiceInfo({:08X}, {:08X})", buffer_ptr, buffer_length);
      // XONLINE_E_LOGON_NO_NETWORK_CONNECTION
      return 0x80151802;
    }
    case 0x0005800E: {
      // XUserMuteListQuery(dwUserIndex, XuidRemoteTalker, pfOnMuteList):
      //   buffer_ptr (arg1)    = { be_u32 user_index, u32 pad, be_u64 xuid, be_u32 out_result }
      //   buffer_length (arg2) = guest pointer to be_u32 pfOnMuteList (BOOL*)
      REXXAM_DEBUG("XUserMuteListQuery({:08X}, {:08X})", buffer_ptr, buffer_length);
      memory::store<be_u32>(membase_.TranslateVirtual(buffer_length), 0);
      memory::store<be_u32>(buffer + 16, 0);
      return kernel::X_E_SUCCESS;
    }
    case 0x00058020: {
      // The library in the title sends its argument list in place of the length.
      return EnumerateFriends(title_, buffer_length);
    }
    case 0x00058023: {
      REXXAM_DEBUG("CXLiveMessaging::XMessageGameInviteGetAcceptedInfo({:08X}, {:08X})", buffer_ptr,
                   buffer_length);
#if REXGLUE_ENABLE_REXNET
      return GetAcceptedInvite(title_, buffer_length);
#else
      return kernel::X_E_FAIL;
#endif
    }
    case 0x00058035: {
      REXXAM_DEBUG("XStorageBuildServerPath({:08X}, {:08X})", buffer_ptr, buffer_length);
      return BuildServerPath(title_, buffer_ptr);
    }
    case 0x00058046: {
      REX_XAM_STUB("XLiveBaseUnk58046({:08X}, {:08X})", buffer_ptr, buffer_length);
      return kernel::X_E_SUCCESS;
    }
    case 0x00058037: {
      REXXAM_DEBUG("XPresenceInitialize({:08X}, {:08X})", buffer_ptr, buffer_length);
      return kernel::X_E_SUCCESS;
    }
    default:
      break;
  }
  if (message >= 0x00050000 && message < 0x00058000) {
    // A call of an online service, which no server answers. Titles try again later.
    REXXAM_DEBUG("online service call {:08X} declined", message);
    return kernel::X_E_FAIL;
  }
  REXXAM_FAIL(kernel::X_E_FAIL,
              "Unimplemented XLIVEBASE message app={:08X}, msg={:08X}, arg1={:08X}, "
              "arg2={:08X}",
              GetAppID(), message, buffer_ptr, buffer_length);
}

}  // namespace apps

}  // namespace xam
}  // namespace rex
