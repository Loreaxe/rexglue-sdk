/**
 * @file        xam/rexnet_glue.cpp
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include "xam/rexnet_glue.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include <rex/filesystem/xdbf.h>
#include <rex/kernel/object/notification_broadcaster.h>
#include <rex/net/rexnet.h>
#include <rex/string/text.h>

#include "xam/net_session.h"
#include "xam/virtual_network.h"
#include "xam/xam_module.h"
#include "xam/xam_state.h"

namespace rex::xam {

static_assert(kVirtualNetwork == net::VirtualIpTable::kNetworkBase);
static_assert(kDefaultLocalAddress == net::RexNet::kLocalVip);

namespace {

/** Moves the traffic of the virtual network with a RexNet instance. */
class RexNetCarrier final : public IVirtualCarrier {
 public:
  explicit RexNetCarrier(net::RexNet& rexnet) : rexnet_(rexnet) {}

  u32 GetLocalAddress() override { return rexnet_.local_vip(); }

  bool CarriesBroadcasts() override { return rexnet_.syslink_enabled(); }

  void SendDatagram(u32 address, u16 src_port, u16 dst_port, std::span<const u8> data) override {
    rexnet_.SendDatagram(address, src_port, dst_port, data.data(), static_cast<u32>(data.size()));
  }

  void ConnectStream(u32 address, u16 src_port, u16 dst_port) override {
    rexnet_.StreamConnect(address, src_port, dst_port);
  }

  void SendStream(u64 stream, std::span<const u8> data) override {
    rexnet_.StreamSend(stream, data.data(), static_cast<u32>(data.size()));
  }

  void CloseStream(u64 stream) override { rexnet_.StreamClose(stream); }

 private:
  net::RexNet& rexnet_;
};

std::mutex g_mutex; /**< Guards the start and the stop. */
u32 g_startups = 0;
std::unique_ptr<RexNetCarrier> g_carrier;

/** Splits a list at its commas and leaves out spaces and empty entries. */
std::vector<std::string> SplitList(std::string_view text) {
  std::vector<std::string> entries;
  while (!text.empty()) {
    const size_t comma = std::min(text.find(','), text.size());
    std::string_view entry = text.substr(0, comma);
    text.remove_prefix(std::min(comma + 1, text.size()));
    const size_t first = entry.find_first_not_of(" \t");
    if (first == std::string_view::npos) {
      continue;
    }
    entry = entry.substr(first, entry.find_last_not_of(" \t") - first + 1);
    entries.emplace_back(entry);
  }
  return entries;
}

/** Finds rexnet.toml where the kernel looks for the other metadata of a title. */
std::optional<std::filesystem::path> FindGameConfig() {
  const XAMSettings& settings = GetXAMSettings();
  std::vector<std::filesystem::path> folders;
  if (const auto metadata = settings.metadata_root->Get(); !metadata.empty()) {
    folders = {metadata};
  } else if (const auto game = settings.game_root->Get(); !game.empty()) {
    folders = {game / "metadata", game.parent_path() / "metadata", game};
  }
  for (const auto& folder : folders) {
    std::error_code ec;
    if (auto file = folder / "rexnet.toml"; std::filesystem::exists(file, ec)) {
      return file;
    }
  }
  return std::nullopt;
}

/** Reads the name the player set in the overlay, empty when there is none. */
std::string ReadDisplayName(const std::filesystem::path& data_dir) {
  std::ifstream file(data_dir / "display_name.txt");
  std::string name((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  while (!name.empty() && (name.back() == '\n' || name.back() == '\r')) {
    name.pop_back();
  }
  return name;
}

void ConnectSinks(net::RexNet& rexnet) {
  rexnet.SetStreamSinks(
      [](u64 stream, u32 address, u16 local_port, u16 remote_port) {
        const bool taken =
            VirtualNetwork::Get().OfferConnection(stream, address, local_port, remote_port);
        if (taken) {
          REXXAM_INFO("connection from 10.77.{}.{}:{} on port {}", (address >> 8) & 0xFF,
                      address & 0xFF, remote_port, local_port);
        }
        return taken;
      },
      [](u64 stream, const u8* data, u32 length) {
        VirtualNetwork::Get().DeliverStream(stream, {data, length});
      },
      [](u64 stream) { VirtualNetwork::Get().EndStream(stream); },
      [](u32 address, u16 port, u64 stream) {
        REXXAM_INFO("connection to 10.77.{}.{}:{} {}", (address >> 8) & 0xFF, address & 0xFF, port,
                    stream ? "established" : "failed");
        VirtualNetwork::Get().FinishConnect(address, port, stream);
      });
  rexnet.SetDatagramSink([](u32 address, u16 src_port, u16 dst_port, const u8* data, u32 length) {
    return VirtualNetwork::Get().DeliverDatagram(address, src_port, dst_port, {data, length});
  });
  rexnet.SetNotifySink([](u32 id, u32 param) {
    if (FindCurrentXAM()) {
      CurrentTitle().notifier.BroadcastNotification(id, param);
    }
  });
}

/**
 * Signs the profile in with the identity of the player.
 *
 * The XUID comes from the key of the player, so an installation is the same player in every title.
 * The name is the pseudonym and not the display name: a title puts it into its own packets, which
 * reach players who are not friends, and those never get the display name.
 */
void SignIn(XAMState& xam, net::RexNet& rexnet) {
  UserProfile& profile = xam.GetUserProfile();
  profile.SetIdentity(net::RexNet::XuidFromPeer(rexnet.local_peer_id()), rexnet.profile_name());
  // A title reads the sign in state once and again only after the first notification. The second
  // tells it that the connection works.
  xam.GetNetSession().AnnounceOnline();
  CurrentTitle().notifier.BroadcastNotification(net::kXNotifySystemSignInChanged, 1);
  CurrentTitle().notifier.BroadcastNotification(net::kXNotifyLiveConnectionChanged,
                                                net::kXOnlineLogonConnectionEstablished);
  REXXAM_INFO("signed in as {:016X}", profile.GetXUID());
}

bool Start(XAMState& xam, RexNetSettings& settings) {
  net::RexNetOptions options;
  options.title_id = xam.GetTitleID();
  options.force_tunnel = settings.force_tunnel.Get();
  options.loopback_only = settings.loopback_only.Get();
  options.listen_port = static_cast<u16>(settings.listen_port.Get());
  options.game_port = static_cast<u16>(settings.game_port.Get());
  options.idle_wait_ms = settings.idle_wait_ms.Get();
  options.syslink = [&settings] { return settings.syslink.Get(); };
  options.set_syslink = [&settings](bool over_wan) {
    if (auto stored = settings.syslink.Set(over_wan); !stored) {
      REXXAM_WARN("{}", stored.error().message);
    }
  };

  const std::filesystem::path& user_root = CurrentTitle().user_data_root;
  options.data_dir = (user_root.empty() ? std::filesystem::path(".") : user_root) / "rexnet";
  options.display_name = ReadDisplayName(options.data_dir);
  if (options.display_name.empty()) {
    options.display_name = settings.display_name.Get();
  }

  const std::string bootstrap = settings.bootstrap.Get();
  options.use_default_bootstrap = bootstrap == "amino";
  if (bootstrap != "amino" && bootstrap != "none") {
    options.bootstrap = SplitList(bootstrap);
  }

  // Before the start, since the core takes the peers and relays of the title only then.
  std::optional<net::GameConfig> config;
  const auto config_path = FindGameConfig();
  if (config_path) {
    config = net::RexNet::LoadGameConfig(*config_path);
  }
  if (config) {
    // They come on top of the public set, which only the player turns off.
    options.relays = config->relays;
    options.bootstrap.insert(options.bootstrap.end(), config->bootstrap.begin(),
                             config->bootstrap.end());
  }

  if (config && options.loopback_only) {
    // Discord would show the session to friends who cannot reach it.
    config->discord_application_id.clear();
  }

  net::RexNet* rexnet = net::RexNet::InitializeShared(options);
  if (!rexnet) {
    REXXAM_ERROR("RexNet did not start, the title is offline");
    return false;
  }
  ConnectSinks(*rexnet);
  g_carrier = std::make_unique<RexNetCarrier>(*rexnet);
  VirtualNetwork::Get().SetCarrier(g_carrier.get());

  // Friends see the name of the game instead of its ID.
  if (const auto xdbf = xam.OpenTitleXDBF(); xdbf && xdbf->IsValid()) {
    rexnet->SetGameTitleName(xdbf->GetTitle());
  }
  if (config) {
    rexnet->SetGameConfig(std::move(*config));
  } else if (!config_path) {
    REXXAM_WARN("no rexnet.toml found for the title, players nearby and rich presence are off");
  }
  // System Link broadcasts go to the subnet of the shard, so without one they reach nobody. After
  // the configuration, which may leave the shard off.
  if (settings.syslink.Get()) {
    rexnet->EnableAmbientShard();
  }
  // Players the search cannot find.
  for (const std::string& address : SplitList(settings.connect.Get())) {
    rexnet->ConnectManual(address);
  }
  SignIn(xam, *rexnet);
  return true;
}

void Stop() {
  // The sockets first: no guest thread is inside the instance once this returns.
  VirtualNetwork::Get().SetCarrier(nullptr);
  net::RexNet::DestroyShared();
  g_carrier.reset();
}

}  // namespace

void StartRexNet() {
  std::lock_guard lock(g_mutex);
  RexNetSettings* settings = GetRexNetSettings();
  if (!settings || !settings->enabled.Get()) {
    return;
  }
  if (!net::RexNet::shared() && !Start(CurrentXAM(), *settings)) {
    return;
  }
  ++g_startups;
}

void StopRexNet() {
  std::lock_guard lock(g_mutex);
  if (g_startups != 0 && --g_startups == 0) {
    Stop();
  }
}

void EndRexNet() {
  std::lock_guard lock(g_mutex);
  g_startups = 0;
  Stop();
}

}  // namespace rex::xam
