/**
 * @file        xam/virtual_network.cpp
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "xam/virtual_network.h"

#include <algorithm>
#include <cstring>

#include "xam/categories.h"

namespace rex::xam {

namespace {

constexpr u32 kLoopbackAddress = 0x7F000001;
constexpr u32 kLimitedBroadcast = 0xFFFFFFFF;

/** Removes the entries of a table that belong to a socket or to one that is gone. */
template <typename Table>
void Forget(Table& table, const VirtualSocketPtr& socket) {
  std::erase_if(table, [&](const auto& entry) {
    const VirtualSocketPtr found = entry.second.lock();
    return !found || found == socket;
  });
}

template <typename Table, typename Key>
VirtualSocketPtr Find(const Table& table, const Key& key) {
  const auto it = table.find(key);
  return it == table.end() ? nullptr : it->second.lock();
}

}  // namespace

VirtualSocket::VirtualSocket() : wake_(rex::platform::Event::CreateManualResetEvent(false)) {}

u16 VirtualSocket::GetPort() const {
  std::lock_guard lock(mutex_);
  return port_;
}

bool VirtualSocket::IsStream() const {
  std::lock_guard lock(mutex_);
  return state_ != StreamState::kNone;
}

bool VirtualSocket::IsListening() const {
  std::lock_guard lock(mutex_);
  return listening_;
}

VirtualSocket::StreamState VirtualSocket::GetStreamState() const {
  std::lock_guard lock(mutex_);
  return state_;
}

std::optional<VirtualDatagram> VirtualSocket::TakeDatagram(bool peek) {
  std::lock_guard lock(mutex_);
  std::optional<VirtualDatagram> taken;
  if (!datagrams_.empty()) {
    if (peek) {
      taken = datagrams_.front();
    } else {
      taken = std::move(datagrams_.front());
      datagrams_.pop_front();
    }
  }
  ResetWhenEmptyLocked();
  return taken;
}

std::optional<VirtualConnection> VirtualSocket::TakeConnection() {
  std::lock_guard lock(mutex_);
  std::optional<VirtualConnection> taken;
  if (!connections_.empty()) {
    taken = std::move(connections_.front());
    connections_.pop_front();
  }
  ResetWhenEmptyLocked();
  return taken;
}

VirtualSocket::ReadResult VirtualSocket::Read(std::span<u8> buffer, bool peek, u32& received) {
  std::lock_guard lock(mutex_);
  received = 0;
  const size_t waiting = bytes_.size() - read_offset_;
  if (waiting != 0) {
    const size_t count = std::min(waiting, buffer.size());
    std::memcpy(buffer.data(), bytes_.data() + read_offset_, count);
    received = static_cast<u32>(count);
    if (!peek) {
      read_offset_ += count;
      if (read_offset_ == bytes_.size()) {
        bytes_.clear();
        read_offset_ = 0;
      }
    }
    ResetWhenEmptyLocked();
    return ReadResult::kData;
  }
  if (end_ || closed_) {
    return ReadResult::kEnd;
  }
  ResetWhenEmptyLocked();
  return ReadResult::kNothing;
}

u32 VirtualSocket::GetAvailable() const {
  std::lock_guard lock(mutex_);
  if (!datagrams_.empty()) {
    return static_cast<u32>(datagrams_.front().data.size());
  }
  return static_cast<u32>(bytes_.size() - read_offset_);
}

bool VirtualSocket::IsReadable() {
  std::lock_guard lock(mutex_);
  ResetWhenEmptyLocked();
  return HasDataLocked();
}

bool VirtualSocket::IsWritable() const {
  std::lock_guard lock(mutex_);
  return state_ == StreamState::kConnected;
}

void VirtualSocket::SetSignal(std::function<void()> signal) {
  std::shared_ptr<const std::function<void()>> call;
  {
    std::lock_guard lock(mutex_);
    signal_ = signal ? std::make_shared<const std::function<void()>>(std::move(signal)) : nullptr;
    // The title may have missed the arrival it never watched for.
    if (HasDataLocked()) {
      call = signal_;
    }
  }
  if (call) {
    (*call)();
  }
}

bool VirtualSocket::HasDataLocked() const {
  // The end of a stream and a failed dial are read too: the read reports them.
  return !datagrams_.empty() || !connections_.empty() || !bytes_.empty() || end_ ||
         state_ == StreamState::kFailed;
}

void VirtualSocket::ResetWhenEmptyLocked() {
  if (wake_ && !closed_ && !HasDataLocked()) {
    wake_->Reset();
  }
}

void VirtualSocket::Notify() {
  std::shared_ptr<const std::function<void()>> call;
  {
    std::lock_guard lock(mutex_);
    if (wake_) {
      wake_->Set();
    }
    call = signal_;
  }
  if (call) {
    (*call)();
  }
}

bool VirtualSocket::PushDatagram(VirtualDatagram datagram) {
  {
    std::lock_guard lock(mutex_);
    if (closed_) {
      return false;
    }
    if (datagrams_.size() >= kMaxDatagrams) {
      if (++dropped_ == 1 || dropped_ % 1000 == 0) {
        REXXAM_WARN("the title does not read its port {}, {} datagrams dropped", port_, dropped_);
      }
      return false;
    }
    datagrams_.push_back(std::move(datagram));
  }
  Notify();
  return true;
}

VirtualNetwork& VirtualNetwork::Get() {
  static VirtualNetwork network;
  return network;
}

void VirtualNetwork::SetCarrier(IVirtualCarrier* carrier) {
  {
    std::unique_lock lock(carrier_mutex_);
    carrier_ = carrier;
    up_.store(carrier != nullptr, std::memory_order_release);
  }
  if (carrier) {
    return;
  }
  std::vector<VirtualSocketPtr> ended;
  {
    std::lock_guard lock(mutex_);
    for (const auto& [stream, weak] : streams_) {
      if (VirtualSocketPtr socket = weak.lock()) {
        ended.push_back(std::move(socket));
      }
    }
    for (const auto& [target, sockets] : dialing_) {
      for (const WeakSocket& weak : sockets) {
        if (VirtualSocketPtr socket = weak.lock()) {
          ended.push_back(std::move(socket));
        }
      }
    }
    streams_.clear();
    dialing_.clear();
  }
  for (const VirtualSocketPtr& socket : ended) {
    {
      std::lock_guard lock(socket->mutex_);
      if (socket->state_ == VirtualSocket::StreamState::kConnecting) {
        socket->state_ = VirtualSocket::StreamState::kFailed;
      }
      socket->end_ = true;
    }
    socket->Notify();
  }
}

u32 VirtualNetwork::GetLocalAddress() const {
  std::shared_lock lock(carrier_mutex_);
  return carrier_ ? carrier_->GetLocalAddress() : kDefaultLocalAddress;
}

void VirtualNetwork::Bind(const VirtualSocketPtr& socket, u16 port, bool datagram) {
  {
    std::lock_guard lock(socket->mutex_);
    socket->port_ = port;
    socket->datagram_ = datagram;
  }
  if (datagram) {
    std::lock_guard lock(mutex_);
    datagram_ports_[port] = socket;
  }
}

void VirtualNetwork::Listen(const VirtualSocketPtr& socket) {
  u16 port = 0;
  {
    std::lock_guard lock(socket->mutex_);
    socket->listening_ = true;
    port = socket->port_;
  }
  std::lock_guard lock(mutex_);
  listeners_[port] = socket;
}

bool VirtualNetwork::Send(const VirtualSocketPtr& socket, u32 address, u16 port, bool may_broadcast,
                          std::span<const u8> data) {
  const u16 own_port = socket->GetPort();
  u32 local_source = 0;
  {
    std::shared_lock lock(carrier_mutex_);
    if (!carrier_) {
      return false;
    }
    // A title takes its own address and derives the broadcast of its subnet from it, so both
    // spellings mean the players nearby. System Link is a local facility: it goes to the virtual
    // network only when the player chose that.
    const bool directed = IsVirtualAddress(address) && (address & 0xFF) == 0xFF;
    const bool broadcast = directed || (address == kLimitedBroadcast && may_broadcast);
    const bool loopback = (address >> 24) == 127;
    const bool own = !broadcast && IsVirtualAddress(address) &&
                     (address == carrier_->GetLocalAddress() || address == kDefaultLocalAddress);
    if (loopback) {
      local_source = kLoopbackAddress;
    } else if (own) {
      local_source = address;
    } else if (broadcast ? !carrier_->CarriesBroadcasts() : !IsVirtualAddress(address)) {
      return false;
    } else {
      carrier_->SendDatagram(address, own_port, port, data);
      return true;
    }
  }
  // To this console. A port of the title exists only here, not on the loopback address of the
  // host. As on a console the send succeeds whether or not a socket is bound there. Titles depend
  // on the delivery, for example to tell their own session that a member left.
  DeliverDatagram(local_source, own_port, port, data);
  return true;
}

bool VirtualNetwork::Connect(const VirtualSocketPtr& socket, u32 address, u16 port) {
  std::shared_lock carrier_lock(carrier_mutex_);
  if (!carrier_) {
    return false;
  }
  u16 own_port = 0;
  {
    std::lock_guard lock(socket->mutex_);
    if (socket->state_ != VirtualSocket::StreamState::kNone) {
      return true;
    }
    socket->state_ = VirtualSocket::StreamState::kConnecting;
    own_port = socket->port_;
  }
  {
    std::lock_guard lock(mutex_);
    dialing_[{address, port}].push_back(socket);
  }
  carrier_->ConnectStream(address, own_port, port);
  return true;
}

bool VirtualNetwork::SendStream(const VirtualSocketPtr& socket, std::span<const u8> data) {
  u64 stream = 0;
  {
    std::lock_guard lock(socket->mutex_);
    if (socket->state_ != VirtualSocket::StreamState::kConnected || socket->stream_ == 0) {
      return false;
    }
    stream = socket->stream_;
  }
  std::shared_lock lock(carrier_mutex_);
  if (!carrier_) {
    return false;
  }
  carrier_->SendStream(stream, data);
  return true;
}

void VirtualNetwork::Shutdown(const VirtualSocketPtr& socket) {
  u64 stream = 0;
  {
    std::lock_guard lock(socket->mutex_);
    if (socket->state_ == VirtualSocket::StreamState::kNone) {
      return;
    }
    stream = std::exchange(socket->stream_, 0);
    socket->end_ = true;
  }
  if (stream != 0) {
    {
      std::lock_guard lock(mutex_);
      streams_.erase(stream);
    }
    std::shared_lock lock(carrier_mutex_);
    if (carrier_) {
      carrier_->CloseStream(stream);
    }
  }
  socket->Notify();
}

void VirtualNetwork::Close(const VirtualSocketPtr& socket) {
  std::deque<VirtualConnection> refused;
  u64 stream = 0;
  {
    std::lock_guard lock(socket->mutex_);
    if (socket->closed_) {
      return;
    }
    socket->closed_ = true;
    socket->signal_ = nullptr;
    refused.swap(socket->connections_);
    stream = std::exchange(socket->stream_, 0);
    if (socket->wake_) {
      socket->wake_->Set();
    }
  }
  {
    std::lock_guard lock(mutex_);
    Forget(datagram_ports_, socket);
    Forget(listeners_, socket);
    Forget(streams_, socket);
    for (auto& [target, sockets] : dialing_) {
      std::erase_if(sockets, [&](const WeakSocket& weak) { return weak.lock() == socket; });
    }
    std::erase_if(dialing_, [](const auto& entry) { return entry.second.empty(); });
  }
  if (stream == 0 && refused.empty()) {
    return;
  }
  if (stream != 0) {
    std::shared_lock lock(carrier_mutex_);
    if (carrier_) {
      carrier_->CloseStream(stream);
    }
  }
  for (const VirtualConnection& connection : refused) {
    Close(connection.socket);
  }
}

bool VirtualNetwork::DeliverDatagram(u32 address, u16 src_port, u16 dst_port,
                                     std::span<const u8> data) {
  VirtualSocketPtr socket;
  {
    std::lock_guard lock(mutex_);
    socket = Find(datagram_ports_, dst_port);
  }
  return socket &&
         socket->PushDatagram({address, src_port, std::vector<u8>(data.begin(), data.end())});
}

bool VirtualNetwork::OfferConnection(u64 stream, u32 address, u16 local_port, u16 remote_port) {
  VirtualSocketPtr listener;
  {
    std::lock_guard lock(mutex_);
    listener = Find(listeners_, local_port);
  }
  if (!listener) {
    return false;
  }
  auto socket = std::make_shared<VirtualSocket>();
  socket->state_ = VirtualSocket::StreamState::kConnected;
  socket->stream_ = stream;
  socket->port_ = local_port;
  {
    std::lock_guard lock(mutex_);
    streams_[stream] = socket;
  }
  bool offered = false;
  {
    std::lock_guard lock(listener->mutex_);
    if (!listener->closed_) {
      listener->connections_.push_back({socket, address, remote_port});
      offered = true;
    }
  }
  if (!offered) {
    std::lock_guard lock(mutex_);
    streams_.erase(stream);
    return false;
  }
  listener->Notify();
  return true;
}

VirtualSocketPtr VirtualNetwork::FindStream(u64 stream) const {
  std::lock_guard lock(mutex_);
  return Find(streams_, stream);
}

void VirtualNetwork::DeliverStream(u64 stream, std::span<const u8> data) {
  if (const VirtualSocketPtr socket = FindStream(stream)) {
    {
      std::lock_guard lock(socket->mutex_);
      socket->bytes_.insert(socket->bytes_.end(), data.begin(), data.end());
    }
    socket->Notify();
  }
}

void VirtualNetwork::EndStream(u64 stream) {
  if (const VirtualSocketPtr socket = FindStream(stream)) {
    {
      std::lock_guard lock(socket->mutex_);
      socket->end_ = true;
    }
    socket->Notify();
  }
}

void VirtualNetwork::FinishConnect(u32 address, u16 port, u64 stream) {
  VirtualSocketPtr socket;
  {
    std::lock_guard lock(mutex_);
    if (auto it = dialing_.find({address, port}); it != dialing_.end()) {
      while (!socket && !it->second.empty()) {
        socket = it->second.front().lock();
        it->second.pop_front();
      }
      if (it->second.empty()) {
        dialing_.erase(it);
      }
    }
    if (socket && stream != 0) {
      streams_[stream] = socket;
    }
  }
  bool stranded = stream != 0;
  if (socket) {
    std::lock_guard lock(socket->mutex_);
    // A socket the title shut down or closed while it dialed takes no stream.
    if (!socket->closed_ && !socket->end_) {
      socket->state_ = stream != 0 ? VirtualSocket::StreamState::kConnected
                                   : VirtualSocket::StreamState::kFailed;
      socket->stream_ = stream;
      stranded = false;
    }
  }
  if (stranded) {
    {
      std::lock_guard lock(mutex_);
      streams_.erase(stream);
    }
    std::shared_lock lock(carrier_mutex_);
    if (carrier_) {
      carrier_->CloseStream(stream);
    }
    return;
  }
  if (socket) {
    socket->Notify();
  }
}

}  // namespace rex::xam
