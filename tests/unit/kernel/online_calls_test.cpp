/**
 * @file        tests/unit/kernel/online_calls_test.cpp
 * @brief       Sessions, friends, storage paths and XNet calls of a title that is not online
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 *
 * @remarks     No test here starts RexNet with its settings at their defaults, since those contact
 *              the public peer search.
 */

#include "rex_test.h"

#include <initializer_list>
#include <string>
#include <string_view>

#include <rex/kernel/types/status.h>
#include <rex/settings_registry.h>

#include "kernel_fixture.h"

#if REXGLUE_ENABLE_REXNET
#include <rex/net/rexnet.h>
#endif

using rex::test::Caller;
using rex::test::KernelFixture;

namespace {

constexpr u32 kXGI = 0xFB;
constexpr u32 kXLiveBase = 0xFC;
constexpr u32 kFriendSize = 0xC4;
constexpr u32 kUntouched = 0xA5A5A5A5;

u32 Send(Caller& c, u32 app, u32 message, u32 first, u32 second) {
  return c.XAM("XMsgInProcessCall", {app, message, first, second});
}

/** A guest buffer filled with words. */
u32 Words(Caller& c, std::initializer_list<u32> words) {
  const u32 address = c.Alloc(static_cast<u32>(words.size() * 4));
  u32 offset = 0;
  for (const u32 word : words) {
    c.Store32(address + offset, word);
    offset += 4;
  }
  return address;
}

/** The argument list of the online library, each entry a pointer to a value. */
u32 ArgumentList(Caller& c, std::initializer_list<u32> pointers) {
  constexpr u32 kEntrySize = 16;
  constexpr u32 kValue = 12;
  constexpr u32 kCount = 512;
  constexpr u32 kPointer = 4;
  const u32 list = c.Alloc(kCount + 4);
  u32 index = 0;
  for (const u32 pointer : pointers) {
    c.Store32(list + index * kEntrySize, kPointer);
    c.Store32(list + index * kEntrySize + kValue, pointer);
    ++index;
  }
  c.Store32(list + kCount, index);
  return list;
}

u32 AllocWide(Caller& c, std::string_view text) {
  const u32 address = c.Alloc(static_cast<u32>((text.size() + 2) * 2));
  for (size_t i = 0; i < text.size(); ++i) {
    c.GetBase()[address + i * 2 + 1] = static_cast<u8>(text[i]);
  }
  return address;
}

std::string LoadWide(Caller& c, u32 address) {
  std::string text;
  for (; c.Load8(address + 1) != 0; address += 2) {
    text.push_back(static_cast<char>(c.Load8(address + 1)));
  }
  return text;
}

struct StoragePath {
  u32 result = 0;
  u32 length = 0;
  std::string text;
};

StoragePath BuildPath(Caller& c, u32 facility, u64 xuid, std::string_view name, u32 capacity) {
  constexpr u32 kBuildServerPath = 0x00058035;
  const u32 path = c.Alloc(1024);
  const u32 length = Words(c, {capacity});
  const u32 args = c.Alloc(40);
  c.Store64(args + 8, xuid);
  c.Store32(args + 16, facility);
  c.Store32(args + 28, AllocWide(c, name));
  c.Store32(args + 32, path);
  c.Store32(args + 36, length);
  StoragePath built;
  built.result = Send(c, kXLiveBase, kBuildServerPath, args, 40);
  built.length = c.Load32(length);
  built.text = LoadWide(c, path);
  return built;
}

/** An XNADDR with only its two addresses set. */
u32 PlayerAddress(Caller& c, u32 local, u32 online) {
  const u32 address = c.Alloc(36);
  c.Store32(address, local);
  c.Store32(address + 4, online);
  return address;
}

}  // namespace

REX_TEST_CASE("sessions: every step of a session succeeds offline", "[kernel][session]") {
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    const u32 session = c.Alloc(64);
    const u32 info = c.Alloc(60);
    c.Store32(info, kUntouched);
    // Create, join, start, end, leave, delete, in the order of a title.
    CHECK(Send(c, kXGI, 0x000B0010, Words(c, {session, 1, 4, 0, 0, info, 0}), 28) == 0);
    CHECK(c.Load32(info) == kUntouched);
    CHECK(Send(c, kXGI, 0x000B0012, Words(c, {session, 1, 0, c.Alloc(4), c.Alloc(4)}), 20) == 0);
    CHECK(Send(c, kXGI, 0x000B0014, Words(c, {session, 0, 0, 0}), 16) == 0);
    CHECK(Send(c, kXGI, 0x000B0015, Words(c, {session, 0, 0, 0}), 16) == 0);
    CHECK(Send(c, kXGI, 0x000B0013, Words(c, {session, 1, 0, c.Alloc(4), 0}), 20) == 0);
    CHECK(Send(c, kXGI, 0x000B0011, Words(c, {session, 0, 0, 0}), 16) == 0);
  });
}

REX_TEST_CASE("sessions: statistics are taken with any message length", "[kernel][session]") {
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    for (const u32 length : {0u, 20u, 24u}) {
      const u32 args = Words(c, {c.Alloc(4), 0, 0, 0, 0, 0});
      CHECK(Send(c, kXGI, 0x000B0025, args, length) == 0);
      CHECK(Send(c, kXGI, 0x000B0026, args, length) == 0);
    }
  });
}

REX_TEST_CASE("sessions: a search by ID finds nothing offline and says so", "[kernel][session]") {
  constexpr u32 kSearchByID = 0x000B001B;
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    const u32 results = Words(c, {kUntouched, kUntouched, kUntouched});
    CHECK(Send(c, kXGI, kSearchByID, Words(c, {0, 0xAE010203, 0x04050607, 100, results}), 20) == 0);
    CHECK(c.Load32(results) == 0);
    CHECK(c.Load32(results + 4) == 0);
    CHECK(c.Load32(results + 8) == kUntouched);
    // A buffer without room for the header stays as it is, and so does a missing one.
    const u32 small = Words(c, {kUntouched, kUntouched});
    CHECK(Send(c, kXGI, kSearchByID, Words(c, {0, 0, 0, 4, small}), 20) == 0);
    CHECK(c.Load32(small) == kUntouched);
    CHECK(Send(c, kXGI, kSearchByID, Words(c, {0, 0, 0, 100, 0}), 20) == 0);
  });
}

REX_TEST_CASE("friends: the enumerator is empty offline and has the size of its friends",
              "[kernel][friends]") {
  constexpr u32 kMax = 5;
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    const u32 size = c.Alloc(4);
    const u32 handle = c.Alloc(4);
    REQUIRE(c.XAM("XFriendsCreateEnumerator", {0, 0, kMax, size, handle}) == 0);
    CHECK(c.Load32(size) == kMax * kFriendSize);
    REQUIRE(c.Load32(handle) != 0);
    const u32 count = Words(c, {kUntouched});
    CHECK(c.XAM("XamEnumerate",
                {c.Load32(handle), 0, c.Alloc(kMax * kFriendSize), kMax * kFriendSize, count, 0}) ==
          rex::kernel::X_ERROR_NO_MORE_FILES);
    CHECK(c.Load32(count) == 0);
    CHECK(c.Kernel("NtClose", {c.Load32(handle)}) == 0);
  });
}

REX_TEST_CASE("friends: the enumerator refuses counts outside the friends list",
              "[kernel][friends]") {
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    constexpr u32 kInvalid = rex::kernel::X_ERROR_INVALID_PARAMETER;
    const u32 size = c.Alloc(4);
    const u32 handle = c.Alloc(4);
    CHECK(c.XAM("XFriendsCreateEnumerator", {0, 0, 0, size, handle}) == kInvalid);
    CHECK(c.XAM("XFriendsCreateEnumerator", {0, 0, 101, size, handle}) == kInvalid);
    CHECK(c.XAM("XFriendsCreateEnumerator", {0, 100, 1, size, handle}) == kInvalid);
    CHECK(c.XAM("XFriendsCreateEnumerator", {0, 0, 1, size, 0}) == kInvalid);
    CHECK(c.Load32(handle) == 0);
  });
}

REX_TEST_CASE("friends: the online library passes its arguments as a list", "[kernel][friends]") {
  constexpr u32 kEnumerate = 0x00058020;
  constexpr u32 kMax = 3;
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    const u32 user = c.Alloc(4);
    const u32 first = c.Alloc(4);
    const u32 count = Words(c, {kMax});
    const u32 size = c.Alloc(4);
    const u32 handle = c.Alloc(4);
    REQUIRE(Send(c, kXLiveBase, kEnumerate, 0,
                 ArgumentList(c, {user, first, count, size, handle})) == rex::kernel::X_E_SUCCESS);
    CHECK(c.Load32(size) == kMax * kFriendSize);
    REQUIRE(c.Load32(handle) != 0);
    CHECK(c.Kernel("NtClose", {c.Load32(handle)}) == 0);

    // Too few arguments, an argument that is no pointer, and no list at all.
    CHECK(Send(c, kXLiveBase, kEnumerate, 0, ArgumentList(c, {user, first, count, size})) ==
          rex::kernel::X_E_INVALIDARG);
    const u32 wrong = ArgumentList(c, {user, first, count, size, handle});
    c.Store32(wrong + 2 * 16, 1);
    CHECK(Send(c, kXLiveBase, kEnumerate, 0, wrong) == rex::kernel::X_E_INVALIDARG);
    CHECK(Send(c, kXLiveBase, kEnumerate, 0, 0) == rex::kernel::X_E_INVALIDARG);
  });
}

REX_TEST_CASE("online: storage paths name the player and the title", "[kernel][online]") {
  constexpr u32 kClip = 1;
  constexpr u32 kPerTitle = 2;
  constexpr u32 kPerUserTitle = 3;
  constexpr u64 kPlayer = 0x0009000000000123;
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    const StoragePath user = BuildPath(c, kPerUserTitle, kPlayer, "hero.bin", 512);
    CHECK(user.result == rex::kernel::X_E_SUCCESS);
    CHECK(user.text.starts_with("user/0009000000000123/title/"));
    CHECK(user.text.ends_with("/storage/hero.bin"));
    CHECK(user.length == user.text.size() + 1);
    const StoragePath title = BuildPath(c, kPerTitle, 0, "news.txt", 512);
    CHECK(title.text.starts_with("title/"));
    CHECK(title.text.ends_with("/storage/news.txt"));
    CHECK(BuildPath(c, kClip, 0, "a", 512).text.ends_with("/storage/clips/a"));

    // Without room it says how much it needs and writes nothing.
    const StoragePath small = BuildPath(c, kPerUserTitle, kPlayer, "hero.bin", 8);
    CHECK(small.result == rex::kernel::XHRESULTFromWin32(rex::kernel::X_ERROR_INSUFFICIENT_BUFFER));
    CHECK(small.length == user.length);
    CHECK(small.text.empty());
  });
}

REX_TEST_CASE("online: calls that need a server fail, and there is no accepted invitation",
              "[kernel][online]") {
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    const u32 buffer = c.Alloc(64);
    CHECK(Send(c, kXLiveBase, 0x00050000, buffer, 64) == rex::kernel::X_E_FAIL);
    CHECK(Send(c, kXLiveBase, 0x00057FFF, buffer, 64) == rex::kernel::X_E_FAIL);
    const u32 info = Words(c, {kUntouched});
    CHECK(Send(c, kXLiveBase, 0x00058023, 0, ArgumentList(c, {c.Alloc(4), info})) ==
          rex::kernel::X_E_FAIL);
    CHECK(c.Load32(info) == kUntouched);
  });
}

REX_TEST_CASE("net: the XNet calls of a title that is offline reach no player", "[kernel][net]") {
  constexpr u32 kPlayer = 0x0A4D0107;
  constexpr u32 kLost = 3;
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    CHECK(c.XAM("NetDll_XNetConnect", {0, kPlayer}) == 1);
    CHECK(c.XAM("NetDll_XNetGetConnectStatus", {0, kPlayer}) == kLost);
    CHECK(c.XAM("NetDll_XNetUnregisterInAddr", {0, kPlayer}) == 0);
    CHECK(c.XAM("NetDll_XNetInAddrToXnAddr", {0, kPlayer, c.Alloc(36), c.Alloc(8)}) == 1);
    CHECK(c.XAM("NetDll_XNetXnAddrToMachineId", {0, c.Alloc(36), c.Alloc(8)}) == 1);
    CHECK(c.XAM("NetDll_XNetGetEthernetLinkStatus", {0}) == 0);
    CHECK(c.XAM("NetDll_XNetGetBroadcastVersionStatus", {0, 0}) == 0);
    CHECK(c.XAM("NetDll_XNetQosLookup", {0, 0, 0, 0, 0, 0, 0, 0}) != 0);

    // The address of a player is the online one, and the local one without it.
    const u32 address = c.Alloc(4);
    CHECK(c.XAM("NetDll_XNetXnAddrToInAddr",
                {0, PlayerAddress(c, 0xC0A80002, kPlayer), 0, address}) == 0);
    CHECK(c.Load32(address) == kPlayer);
    CHECK(c.XAM("NetDll_XNetXnAddrToInAddr", {0, PlayerAddress(c, 0xC0A80002, 0), 0, address}) ==
          0);
    CHECK(c.Load32(address) == 0xC0A80002);
    CHECK(c.XAM("NetDll_XNetXnAddrToInAddr", {0, PlayerAddress(c, 0, 0), 0, address}) == 1);
  });
}

REX_TEST_CASE("net: a session key says whether the session is online or System Link",
              "[kernel][net]") {
  constexpr u32 kPort = 0x03E8;
  KernelFixture fixture;
  fixture.RunOnGuestThread([](Caller& c) {
    const u32 id = c.Alloc(8);
    const u32 key = c.Alloc(16);
    CHECK(c.XAM("NetDll_XNetGetSystemLinkPort", {0}) == 0);
    REQUIRE(c.XAM("NetDll_XNetCreateKey", {0, id, key}) == 0);
    CHECK(c.Load8(id) == 0xAE);
    CHECK((c.Load32(key) | c.Load32(key + 4) | c.Load32(key + 8) | c.Load32(key + 12)) != 0);
    CHECK(c.XAM("NetDll_XNetSetSystemLinkPort", {0, kPort}) == 0);
    CHECK(c.XAM("NetDll_XNetGetSystemLinkPort", {0}) == kPort);
    REQUIRE(c.XAM("NetDll_XNetCreateKey", {0, id, key}) == 0);
    CHECK(c.Load8(id) == 0x00);
    CHECK(c.XAM("NetDll_XNetRegisterKey", {0, id, key}) == 0);
    CHECK(c.XAM("NetDll_XNetUnregisterKey", {0, id}) == 0);
  });
}

#if REXGLUE_ENABLE_REXNET
REX_TEST_CASE("net: the network of the title starts no RexNet while it is off", "[kernel][net]") {
  constexpr u32 kStatic = 0x4;
  KernelFixture fixture;
  REQUIRE(REX_SETTINGS().SetText("rexnet.enabled", "false"));
  // Not needed while it is off. It keeps a broken switch from contacting the public peer search.
  REQUIRE(REX_SETTINGS().SetText("rexnet.bootstrap", "none"));
  fixture.RunOnGuestThread([](Caller& c) {
    REQUIRE(c.XAM("NetDll_XNetStartup", {0, 0}) == 0);
    CHECK(rex::net::RexNet::shared() == nullptr);
    CHECK(c.XAM("NetDll_XNetGetTitleXnAddr", {0, c.Alloc(36)}) == kStatic);
    CHECK(c.XAM("NetDll_XNetCleanup", {0, 0}) == 0);
  });
}
#endif
