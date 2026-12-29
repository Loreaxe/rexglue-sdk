/**
 * @file        tests/unit/kernel/virtual_network_test.cpp
 * @brief       Guest sockets on a virtual network
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "rex_test.h"

#include <array>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <utility>
#include <vector>

#include "kernel_fixture.h"
#include "xam/net_session.h"
#include "xam/virtual_network.h"

using rex::test::Caller;
using rex::test::KernelFixture;
using rex::xam::VirtualNetwork;

namespace {

constexpr u32 kSocketError = 0xFFFFFFFF;
constexpr u32 kWSAEWOULDBLOCK = 0x2733;
constexpr u32 kWSAECONNREFUSED = 0x274D;
constexpr u32 kOwn = rex::xam::kVirtualNetwork | 0x0105;
constexpr u32 kPeer = rex::xam::kVirtualNetwork | 0x0107;
constexpr u32 kPort = 1000;
constexpr u32 kPeerPort = 1001;
constexpr u32 kReceive = 0;

/** Keeps what the title sends. It is the carrier for as long as it lives. */
class FakeCarrier final : public rex::xam::IVirtualCarrier {
 public:
  struct Sent {
    u32 address = 0;
    u16 src_port = 0;
    u16 dst_port = 0;
    std::vector<u8> data;
  };

  FakeCarrier() { VirtualNetwork::Get().SetCarrier(this); }
  ~FakeCarrier() override { VirtualNetwork::Get().SetCarrier(nullptr); }

  u32 GetLocalAddress() override { return kOwn; }
  bool CarriesBroadcasts() override { return broadcasts; }

  void SendDatagram(u32 address, u16 src_port, u16 dst_port, std::span<const u8> data) override {
    std::lock_guard lock(mutex);
    datagrams.push_back({address, src_port, dst_port, {data.begin(), data.end()}});
  }

  void ConnectStream(u32 address, u16 src_port, u16 dst_port) override {
    std::lock_guard lock(mutex);
    dials.push_back({address, src_port, dst_port, {}});
  }

  void SendStream(u64 stream, std::span<const u8> data) override {
    std::lock_guard lock(mutex);
    streams.emplace_back(stream, std::vector<u8>(data.begin(), data.end()));
  }

  void CloseStream(u64 stream) override {
    std::lock_guard lock(mutex);
    closed.push_back(stream);
  }

  bool broadcasts = false;
  std::mutex mutex;
  std::vector<Sent> datagrams;
  std::vector<Sent> dials;
  std::vector<std::pair<u64, std::vector<u8>>> streams;
  std::vector<u64> closed;
};

constexpr std::array<u8, 4> kBytes{1, 2, 3, 4};

u32 Address(Caller& c, u32 address, u32 port) {
  const u32 name = c.Alloc(16);
  c.Store32(name, 0x00020000 | port);
  c.Store32(name + 4, address);
  return name;
}

u32 BoundSocket(Caller& c, u32 type, u32 protocol) {
  const u32 socket = c.XAM("NetDll_socket", {0, 2, type, protocol});
  REQUIRE(socket != kSocketError);
  REQUIRE(c.XAM("NetDll_bind", {0, socket, Address(c, 0, kPort), 16}) == 0);
  return socket;
}

void SetNonBlocking(Caller& c, u32 socket) {
  constexpr u32 kFIONBIO = 0x8004667E;
  const u32 enable = c.Alloc(4);
  c.Store32(enable, 1);
  REQUIRE(c.XAM("NetDll_ioctlsocket", {0, socket, kFIONBIO, enable}) == 0);
}

/** Selects on one socket and returns the count of ready entries. */
u32 Select(Caller& c, u32 socket, u32 set_index, u32 seconds) {
  const u32 set = c.Alloc(8);
  c.Store32(set, 1);
  c.Store32(set + 4, socket);
  const u32 timeout = c.Alloc(8);
  c.Store32(timeout, seconds);
  std::array<u32, 3> sets{};
  sets[set_index] = set;
  return c.XAM("NetDll_select", {0, 0, sets[0], sets[1], sets[2], timeout});
}

/** Starts the sockets around a body. The carrier is set before, as RexNet sets it. */
void RunWithSockets(KernelFixture& fixture, const std::function<void(Caller&)>& body) {
  fixture.RunOnGuestThread([&](Caller& c) {
    REQUIRE(c.XAM("NetDll_WSAStartup", {0, 0x0202, c.Alloc(0x200)}) == 0);
    body(c);
    CHECK(c.XAM("NetDll_WSACleanup", {0}) == 0);
  });
}

}  // namespace

REX_TEST_CASE("net: datagrams to a player go over the virtual network", "[kernel][net][virtual]") {
  KernelFixture fixture;
  FakeCarrier carrier;
  RunWithSockets(fixture, [&](Caller& c) {
    const u32 socket = BoundSocket(c, 2, 17);
    REQUIRE(c.XAM("NetDll_sendto",
                  {0, socket, c.Alloc(8), 8, 0, Address(c, kPeer, kPeerPort), 16}) == 8);
    REQUIRE(carrier.datagrams.size() == 1);
    CHECK(carrier.datagrams[0].address == kPeer);
    CHECK(carrier.datagrams[0].src_port == kPort);
    CHECK(carrier.datagrams[0].dst_port == kPeerPort);
    CHECK(carrier.datagrams[0].data.size() == 8);

    CHECK(Select(c, socket, kReceive, 0) == 0);
    REQUIRE(VirtualNetwork::Get().DeliverDatagram(kPeer, kPeerPort, kPort, kBytes));
    CHECK(Select(c, socket, kReceive, 1) == 1);
    const u32 buffer = c.Alloc(16);
    const u32 from = c.Alloc(16);
    const u32 length = c.Alloc(4);
    c.Store32(length, 16);
    CHECK(c.XAM("NetDll_recvfrom", {0, socket, buffer, 16, 0, from, length}) == kBytes.size());
    CHECK(c.Load32(buffer) == 0x01020304);
    CHECK(c.Load32(from) == (0x00020000 | kPeerPort));
    CHECK(c.Load32(from + 4) == kPeer);
    CHECK(Select(c, socket, kReceive, 0) == 0);
    CHECK(c.XAM("NetDll_closesocket", {0, socket}) == 0);
    CHECK_FALSE(VirtualNetwork::Get().DeliverDatagram(kPeer, kPeerPort, kPort, kBytes));
  });
}

REX_TEST_CASE("net: a datagram to the own virtual address comes back", "[kernel][net][virtual]") {
  KernelFixture fixture;
  FakeCarrier carrier;
  RunWithSockets(fixture, [&](Caller& c) {
    const u32 socket = BoundSocket(c, 2, 17);
    REQUIRE(c.XAM("NetDll_sendto", {0, socket, c.Alloc(8), 8, 0, Address(c, kOwn, kPort), 16}) ==
            8);
    CHECK(carrier.datagrams.empty());
    CHECK(Select(c, socket, kReceive, 1) == 1);
    CHECK(c.XAM("NetDll_closesocket", {0, socket}) == 0);
  });
}

REX_TEST_CASE("net: broadcasts go over the virtual network only when it carries them",
              "[kernel][net][virtual]") {
  FakeCarrier carrier;
  const auto socket = std::make_shared<rex::xam::VirtualSocket>();
  VirtualNetwork& network = VirtualNetwork::Get();
  network.Bind(socket, kPort, true);
  constexpr u32 kBroadcast = 0xFFFFFFFF;
  CHECK_FALSE(network.Send(socket, kBroadcast, kPeerPort, true, kBytes));
  carrier.broadcasts = true;
  CHECK_FALSE(network.Send(socket, kBroadcast, kPeerPort, false, kBytes));
  CHECK(network.Send(socket, kBroadcast, kPeerPort, true, kBytes));
  CHECK(carrier.datagrams.size() == 1);
  network.Close(socket);
}

REX_TEST_CASE("net: a stream dials a player and ends when the player closes it",
              "[kernel][net][virtual]") {
  KernelFixture fixture;
  FakeCarrier carrier;
  RunWithSockets(fixture, [&](Caller& c) {
    constexpr u64 kStream = 7;
    constexpr u32 kSend = 1;
    const u32 socket = c.XAM("NetDll_socket", {0, 2, 1, 6});
    SetNonBlocking(c, socket);
    REQUIRE(c.XAM("NetDll_connect", {0, socket, Address(c, kPeer, kPeerPort), 16}) == kSocketError);
    CHECK(c.XAM("NetDll_WSAGetLastError") == kWSAEWOULDBLOCK);
    REQUIRE(carrier.dials.size() == 1);
    CHECK(Select(c, socket, kSend, 0) == 0);
    VirtualNetwork::Get().FinishConnect(kPeer, kPeerPort, kStream);
    CHECK(Select(c, socket, kSend, 1) == 1);
    CHECK(c.XAM("NetDll_send", {0, socket, c.Alloc(8), 8, 0}) == 8);
    REQUIRE(carrier.streams.size() == 1);
    CHECK(carrier.streams[0].first == kStream);

    const u32 buffer = c.Alloc(16);
    CHECK(c.XAM("NetDll_recv", {0, socket, buffer, 16, 0}) == kSocketError);
    CHECK(c.XAM("NetDll_WSAGetLastError") == kWSAEWOULDBLOCK);
    VirtualNetwork::Get().DeliverStream(kStream, kBytes);
    VirtualNetwork::Get().EndStream(kStream);
    CHECK(c.XAM("NetDll_recv", {0, socket, buffer, 16, 0}) == kBytes.size());
    CHECK(c.XAM("NetDll_recv", {0, socket, buffer, 16, 0}) == 0);
    CHECK(c.XAM("NetDll_closesocket", {0, socket}) == 0);
  });
}

REX_TEST_CASE("net: a refused dial is in the except set", "[kernel][net][virtual]") {
  KernelFixture fixture;
  FakeCarrier carrier;
  RunWithSockets(fixture, [&](Caller& c) {
    constexpr u32 kExcept = 2;
    const u32 socket = c.XAM("NetDll_socket", {0, 2, 1, 6});
    SetNonBlocking(c, socket);
    REQUIRE(c.XAM("NetDll_connect", {0, socket, Address(c, kPeer, kPeerPort), 16}) == kSocketError);
    VirtualNetwork::Get().FinishConnect(kPeer, kPeerPort, 0);
    CHECK(Select(c, socket, kExcept, 1) == 1);
    CHECK(c.XAM("NetDll_connect", {0, socket, Address(c, kPeer, kPeerPort), 16}) == kSocketError);
    CHECK(c.XAM("NetDll_WSAGetLastError") == kWSAECONNREFUSED);
    CHECK(c.XAM("NetDll_closesocket", {0, socket}) == 0);
  });
}

REX_TEST_CASE("net: an accepted stream has the bytes that came before the accept",
              "[kernel][net][virtual]") {
  KernelFixture fixture;
  FakeCarrier carrier;
  RunWithSockets(fixture, [&](Caller& c) {
    constexpr u64 kStream = 9;
    const u32 listener = BoundSocket(c, 1, 6);
    CHECK_FALSE(VirtualNetwork::Get().OfferConnection(kStream, kPeer, kPort, kPeerPort));
    REQUIRE(c.XAM("NetDll_listen", {0, listener, 1}) == 0);
    REQUIRE(VirtualNetwork::Get().OfferConnection(kStream, kPeer, kPort, kPeerPort));
    VirtualNetwork::Get().DeliverStream(kStream, kBytes);
    CHECK(Select(c, listener, kReceive, 1) == 1);
    const u32 name = c.Alloc(16);
    const u32 length = c.Alloc(4);
    c.Store32(length, 16);
    const u32 accepted = c.XAM("NetDll_accept", {0, listener, name, length});
    REQUIRE(accepted != kSocketError);
    CHECK(c.Load32(name + 4) == kPeer);
    const u32 buffer = c.Alloc(16);
    CHECK(c.XAM("NetDll_recv", {0, accepted, buffer, 16, 0}) == kBytes.size());
    CHECK(c.Load32(buffer) == 0x01020304);
    CHECK(c.XAM("NetDll_closesocket", {0, accepted}) == 0);
    REQUIRE(carrier.closed.size() == 1);
    CHECK(carrier.closed[0] == kStream);
    CHECK(c.XAM("NetDll_closesocket", {0, listener}) == 0);
  });
}

REX_TEST_CASE("net: a socket tells its event about an arrival", "[kernel][net][virtual]") {
  KernelFixture fixture;
  FakeCarrier carrier;
  RunWithSockets(fixture, [&](Caller& c) {
    constexpr u32 kFDRead = 1;
    const u32 socket = BoundSocket(c, 2, 17);
    const u32 event = c.XAM("NetDll_WSACreateEvent");
    REQUIRE(c.XAM("NetDll_WSAEventSelect", {0, socket, event, kFDRead}) == 0);
    REQUIRE(VirtualNetwork::Get().DeliverDatagram(kPeer, kPeerPort, kPort, kBytes));
    const u32 handles = c.Alloc(4);
    c.Store32(handles, event);
    CHECK(c.XAM("NetDll_WSAWaitForMultipleEvents", {1, handles, 0, 0, 0}) == 0);
    CHECK(c.XAM("NetDll_closesocket", {0, socket}) == 0);
    CHECK(c.XAM("NetDll_WSACloseEvent", {event}) == 1);
  });
}

REX_TEST_CASE("net: the first listener that missed the sign in hears of it once", "[xam][net]") {
  constexpr u64 kBoth = 0x3;
  rex::xam::NetSession session;
  CHECK_FALSE(session.AddListener(kBoth, false).signin);
  session.AnnounceOnline();
  CHECK_FALSE(session.AddListener(kBoth, true).signin);

  rex::xam::NetSession late;
  late.AnnounceOnline();
  const auto missed = late.AddListener(kBoth, true);
  CHECK(missed.signin);
  CHECK(missed.connection);
  CHECK_FALSE(late.AddListener(kBoth, true).signin);
}
