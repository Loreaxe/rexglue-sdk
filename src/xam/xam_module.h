/**
 * @file        xam/xam_module.h
 * @brief       The XAM module and the settings it reads
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <span>
#include <string_view>

#include <rex/logging/logger.h>
#include <rex/module.h>
#include <rex/setting.h>
#include <rex/settings_registry.h>
#include <rex/xam/language.h>
#include <rex/xam/title_lifecycle.h>

#include "xam/categories.h"
#include "xam/net_settings.h"
#if REXGLUE_ENABLE_REXNET
#include "xam/rexnet_settings.h"
#endif
#include "xam/xam_title_lifecycle.h"
#include "xam/xam_bodies.h"

REXLOG_TABLE(kXAMLog, xam)

namespace rex::xam {

/** The settings the XAM exports read. Each points into the kernel module or the XAM module. */
struct XAMSettings {
  Setting<bool>* headless = nullptr;    /**< System dialogs return immediately without showing. */
  Setting<u32>* user_country = nullptr; /**< Console country code. */
  Setting<u32>* license_mask = nullptr; /**< Content license mask. */
  Setting<bool>* single_profile = nullptr; /**< The user root is the folder of the one profile. */
  Setting<std::string>* content_title_folders = nullptr; /**< TITLEID=Folder pairs. */
  Setting<std::filesystem::path>* dlc_root = nullptr;    /**< Extracted downloaded content. */
  Setting<std::filesystem::path>* metadata_root = nullptr; /**< Metadata of the title. */
  Setting<std::filesystem::path>* game_root = nullptr;     /**< The game files. */
  Setting<bool>* open_ports = nullptr; /**< Other machines can reach the ports of the title. */
};

#if REXGLUE_ENABLE_REXNET
/** Returns the settings of RexNet, null while the XAM module is not connected. */
RexNetSettings* GetRexNetSettings();
#endif

/** Returns the settings the XAM exports read. */
const XAMSettings& GetXAMSettings();

/** The XAM module. It serves the title events, the title managers and the language detection. */
class XAMModule final : public Module {
 public:
  REX_MODULE_NAME("rexxam")
  REX_NEEDS(ISettingsRegistry, ILogger)

  std::span<const InterfaceType> GetServedInterfaces() const override;
  [[nodiscard]] Result<void> Connect(IInterfaceFactory& factory) override;
  void Disconnect() override;
  [[nodiscard]] Result<void> Init() override;
  void Shutdown() override;
  IInterface* QueryInterface(std::string_view name, u32 version) override;

 private:
  XAMTitleLifecycle events_;
  XAMLanguage language_;
  XAMExports exports_;
  NetSettings net_settings_;
#if REXGLUE_ENABLE_REXNET
  RexNetSettings rexnet_settings_;
#endif
  ISettingsRegistry* settings_ = nullptr;
  ILogger* logger_ = nullptr;
};

}  // namespace rex::xam
