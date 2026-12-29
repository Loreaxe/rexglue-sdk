/**
 * @file        xam/virtual_network.h
 * @brief       Guest sockets on a virtual network instead of the network of the host
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <atomic>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <span>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rex/platform/sync.h>
#include <rex/types.h>
#include <rex/utility.h>

namespace rex::xam {

/** The virtual network is 10.77.0.0/16. Every address here is in host byte order. */
inline constexpr u32 kVirtualNetwork = 0x0A4D0000;
inline constexpr u32 kVirtualNetworkMask = 0xFFFF0000;
/** The own address of a console that has not been given one. */
inline constexpr u32 kDefaultLocalAddress = kVirtualNetwork | 0xFFFE;

/** Reports whether an address is one of the virtual network, its broadcasts included. */
constexpr bool IsVirtualAddress(u32 address) {
  return (address & kVirtualNetworkMask) == kVirtualNetwork;
}

/** What moves the traffic of the virtual network between machines. No call may block. */
class IVirtualCarrier : public NonCopyable {
 public:
  virtual ~IVirtualCarrier() = default;

  /** Returns the address of this console. */
  virtual u32 GetLocalAddress() = 0;

  /** Reports whether broadcasts go to the virtual network instead of the network of the host. */
  virtual bool CarriesBroadcasts() = 0;

  virtual void SendDatagram(u32 address, u16 src_port, u16 dst_port, std::span<const u8> data) = 0;

  /** Dials a stream. The result arrives through VirtualNetwork::FinishConnect. */
  virtual void ConnectStream(u32 address, u16 src_port, u16 dst_port) = 0;

  virtual void SendStream(u64 stream, std::span<const u8> data) = 0;

  virtual void CloseStream(u64 stream) = 0;
};

struct VirtualDatagram {
  u32 address = 0; /**< The sender. */
  u16 port = 0;
  std::vector<u8> data;
};

class VirtualSocket;
using VirtualSocketPtr = std::shared_ptr<VirtualSocket>;

/** A stream a peer opened to a listening port. */
struct VirtualConnection {
  /** The near end. It takes the bytes that arrive before the title accepts the connection. */
  VirtualSocketPtr socket;
  u32 address = 0;
  u16 port = 0;
};

/**
 * The part of a guest socket on the virtual network. The carrier fills it from its own thread and
 * the guest threads empty it.
 *
 * The wake event is set when something arrives. A call that finds nothing resets it under the lock
 * of the socket, so whatever arrives between that call and the wait that follows ends the wait.
 */
class VirtualSocket : public NonCopyable {
 public:
  enum class StreamState : u8 { kNone, kConnecting, kConnected, kFailed };

  enum class ReadResult : u8 { kNothing, kData, kEnd };

  /** Datagrams that may wait for the title. A newer one is dropped, as a full host socket does. */
  static constexpr size_t kMaxDatagrams = 256;

  VirtualSocket();

  /** Returns the event that ends the waits, null when the host could not create one. */
  rex::platform::Event* GetWake() const { return wake_.get(); }

  /** Returns the port of the title, 0 for a socket that is not bound to the virtual network. */
  u16 GetPort() const;

  /** Reports whether the socket is a stream on the virtual network, one that is dialing included.
   */
  bool IsStream() const;

  bool IsListening() const;

  StreamState GetStreamState() const;

  /**
   * Takes the oldest datagram.
   *
   * @param peek True to leave it for the next call.
   */
  std::optional<VirtualDatagram> TakeDatagram(bool peek);

  /** Takes the oldest connection that waits to be accepted. */
  std::optional<VirtualConnection> TakeConnection();

  /**
   * Reads bytes of the stream.
   *
   * @param buffer Receives the bytes.
   * @param peek True to leave them for the next call.
   * @param received Receives the count.
   * @return kEnd once the peer closed the stream and every byte was read.
   */
  ReadResult Read(std::span<u8> buffer, bool peek, u32& received);

  /** Returns the bytes a read would find, for datagrams the size of the oldest. */
  u32 GetAvailable() const;

  /** Reports whether a read or an accept would return at once. Resets the wake event otherwise. */
  bool IsReadable();

  /** Reports whether the stream is connected. */
  bool IsWritable() const;

  /**
   * Calls a function whenever something arrives, and at once when something already waits.
   *
   * @param signal The function, called on the thread of the carrier without a lock. Empty for none.
   */
  void SetSignal(std::function<void()> signal);

 private:
  friend class VirtualNetwork;

  bool HasDataLocked() const;
  void ResetWhenEmptyLocked();

  /** Ends the waits and calls the signal function. */
  void Notify();

  bool PushDatagram(VirtualDatagram datagram);

  mutable std::mutex mutex_; /**< Unranked. No other lock is taken under it. */
  std::unique_ptr<rex::platform::Event> wake_;
  std::shared_ptr<const std::function<void()>> signal_;
  u16 port_ = 0;
  bool datagram_ = false;
  bool listening_ = false;
  bool closed_ = false;
  bool end_ = false; /**< The peer closed the stream. */
  StreamState state_ = StreamState::kNone;
  u64 stream_ = 0;
  u64 dropped_ = 0;
  std::deque<VirtualDatagram> datagrams_;
  std::deque<VirtualConnection> connections_;
  std::vector<u8> bytes_;
  size_t read_offset_ = 0; /**< The bytes of bytes_ already read. */
};

/**
 * Routes the guest sockets of the title over a carrier. While no carrier is set, every call that
 * would route reports that it did not, and the host network is used.
 */
class VirtualNetwork : public NonCopyable {
 public:
  /** The network of the running title. */
  static VirtualNetwork& Get();

  /**
   * Sets the carrier. Returns once no call into the one before runs.
   *
   * @param carrier The carrier, which outlives its use here. Null takes the network down, which
   *        ends the open streams.
   */
  void SetCarrier(IVirtualCarrier* carrier);

  bool IsUp() const { return up_.load(std::memory_order_acquire); }

  /** Returns the address of this console, kDefaultLocalAddress while the network is down. */
  u32 GetLocalAddress() const;

  /** Gives a socket a port of the virtual network. The last socket to take a port gets its data. */
  void Bind(const VirtualSocketPtr& socket, u16 port, bool datagram);

  /** Accepts connections on the port of a stream socket. */
  void Listen(const VirtualSocketPtr& socket);

  /**
   * Sends a datagram when the virtual network takes it.
   *
   * @param socket The sending socket.
   * @param address The destination.
   * @param port The destination port.
   * @param may_broadcast True when the title enabled broadcasts on the socket.
   * @param data The datagram.
   * @return False when the datagram belongs to the network of the host.
   */
  bool Send(const VirtualSocketPtr& socket, u32 address, u16 port, bool may_broadcast,
            std::span<const u8> data);

  /**
   * Dials a stream unless the socket dialed before. The state of the socket has the result.
   *
   * @return False while the network is down.
   */
  bool Connect(const VirtualSocketPtr& socket, u32 address, u16 port);

  /**
   * Sends bytes on a connected stream.
   *
   * @return False when the stream is not connected.
   */
  bool SendStream(const VirtualSocketPtr& socket, std::span<const u8> data);

  /** Ends the stream of a socket. Later reads return its end. */
  void Shutdown(const VirtualSocketPtr& socket);

  /** Takes a socket off the network and ends its waits. */
  void Close(const VirtualSocketPtr& socket);

  /**
   * Hands an arrived datagram to the socket bound to its port.
   *
   * @return False when no socket took it.
   */
  bool DeliverDatagram(u32 address, u16 src_port, u16 dst_port, std::span<const u8> data);

  /**
   * Hands a connection of a peer to the socket that listens on its port.
   *
   * @return False when nothing listens there.
   */
  bool OfferConnection(u64 stream, u32 address, u16 local_port, u16 remote_port);

  void DeliverStream(u64 stream, std::span<const u8> data);

  void EndStream(u64 stream);

  /**
   * Hands the result of a dial to the socket that waits longest for that address and port.
   *
   * @param stream The stream, 0 when the dial failed. One nobody waits for is closed.
   */
  void FinishConnect(u32 address, u16 port, u64 stream);

 private:
  using WeakSocket = std::weak_ptr<VirtualSocket>;

  VirtualSocketPtr FindStream(u64 stream) const;

  std::atomic<bool> up_{false};
  mutable std::shared_mutex carrier_mutex_; /**< Held shared during each call of the carrier. */
  IVirtualCarrier* carrier_ = nullptr;
  mutable std::mutex mutex_; /**< Guards the tables. No other lock is taken under it. */
  std::unordered_map<u16, WeakSocket> datagram_ports_;
  std::unordered_map<u16, WeakSocket> listeners_;
  std::unordered_map<u64, WeakSocket> streams_;
  /** The dialing sockets by address and port, the longest waiting first. */
  std::map<std::pair<u32, u16>, std::deque<WeakSocket>> dialing_;
};

}  // namespace rex::xam
