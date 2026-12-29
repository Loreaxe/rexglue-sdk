/**
 ******************************************************************************
 * Xenia : Xbox 360 Emulator Research Project                                 *
 ******************************************************************************
 * Copyright 2019 Ben Vanik. All rights reserved.                             *
 * Released under the BSD license - see LICENSE in the root for more details. *
 ******************************************************************************
 *
 * @modified    Tom Clay, 2026 - Adapted for ReXGlue runtime
 */

#include "xam/xam_module.h"

#include <format>

#include <rex/logging/logger.h>

#include "xam/xam_state.h"
#include "xam/xam_ui.h"
#include <rex/xam/title_lifecycle.h>
#include <rex/xam/language.h>
#if REXGLUE_ENABLE_REXNET
#include <rex/ui/overlay/rexnet_overlay.h>

#include "rexnet/log.h"
#include "rexnet/panel.h"

REXLOG_TABLE(kRexNetLog, net)
#endif

namespace rex {
namespace xam {

using namespace rex::kernel;

namespace {

XAMSettings g_settings;
#if REXGLUE_ENABLE_REXNET
RexNetSettings* g_rexnet_settings = nullptr;
#endif

template <typename T>
Result<Setting<T>*> FindSetting(ISettingsRegistry& settings, std::string_view name) {
  auto found = settings.Find(name);
  if (!found) {
    return Err<Setting<T>*>(ErrorCategory::kModule,
                            std::format("the setting {} is not registered", name));
  }
  if ((*found)->GetType() != ::rex::detail::TypeOf<T>()) {
    return Err<Setting<T>*>(ErrorCategory::kModule,
                            std::format("the setting {} has an unexpected type", name));
  }
  return static_cast<Setting<T>*>(*found);
}

}  // namespace

const XAMSettings& GetXAMSettings() {
  return g_settings;
}

#if REXGLUE_ENABLE_REXNET
RexNetSettings* GetRexNetSettings() {
  return g_rexnet_settings;
}
#endif

std::span<const InterfaceType> XAMModule::GetServedInterfaces() const {
#if REXGLUE_ENABLE_REXNET
  return ::rex::detail::kInterfaceTypes<IXAMTitleLifecycle, IXAMTitleServices, IXAMLanguage,
                                        IXAMExports, ui::IRexNetPanel>;
#else
  return ::rex::detail::kInterfaceTypes<IXAMTitleLifecycle, IXAMTitleServices, IXAMLanguage,
                                        IXAMExports>;
#endif
}

Result<void> XAMModule::Connect(IInterfaceFactory& factory) {
  settings_ = factory.Get<ISettingsRegistry>();
  logger_ = factory.Get<ILogger>();
  REX_TRY_VOID(logger_->AddCategories(log::kXAMLog));
  if (auto added = settings_->Register(net_settings_); !added) {
    logger_->RemoveCategories(log::kXAMLog);
    return added;
  }
#if REXGLUE_ENABLE_REXNET
  auto rexnet = logger_->AddCategories(log::kRexNetLog);
  if (rexnet) {
    rexnet = settings_->Register(rexnet_settings_);
    if (!rexnet) {
      logger_->RemoveCategories(log::kRexNetLog);
    }
  }
  if (!rexnet) {
    settings_->Unregister(net_settings_);
    logger_->RemoveCategories(log::kXAMLog);
    return rexnet;
  }
  g_rexnet_settings = &rexnet_settings_;
#endif
  return {};
}

void XAMModule::Disconnect() {
#if REXGLUE_ENABLE_REXNET
  g_rexnet_settings = nullptr;
  settings_->Unregister(rexnet_settings_);
  logger_->RemoveCategories(log::kRexNetLog);
#endif
  settings_->Unregister(net_settings_);
  logger_->RemoveCategories(log::kXAMLog);
  logger_ = nullptr;
  settings_ = nullptr;
}

Result<void> XAMModule::Init() {
  XAMSettings found;
  auto headless = FindSetting<bool>(*settings_, "kernel.headless");
  if (!headless) {
    return Err(headless.error());
  }
  found.headless = *headless;
  auto user_country = FindSetting<u32>(*settings_, "kernel.user_country");
  if (!user_country) {
    return Err(user_country.error());
  }
  found.user_country = *user_country;
  auto license_mask = FindSetting<u32>(*settings_, "kernel.license_mask");
  if (!license_mask) {
    return Err(license_mask.error());
  }
  found.license_mask = *license_mask;
  REX_TRY(found.single_profile, FindSetting<bool>(*settings_, "kernel.single_profile"));
  REX_TRY(found.content_title_folders,
          FindSetting<std::string>(*settings_, "kernel.content_title_folders"));
  REX_TRY(found.dlc_root, FindSetting<std::filesystem::path>(*settings_, "kernel.dlc_root"));
  REX_TRY(found.metadata_root,
          FindSetting<std::filesystem::path>(*settings_, "title.metadata_root"));
  REX_TRY(found.game_root, FindSetting<std::filesystem::path>(*settings_, "title.game_root"));
  found.open_ports = &net_settings_.open_ports;
  g_settings = found;
  return {};
}

void XAMModule::Shutdown() {
  g_settings = {};
}

IInterface* XAMModule::QueryInterface(std::string_view name, u32 version) {
  if (name == IXAMTitleLifecycle::kInterface.name &&
      version == IXAMTitleLifecycle::kInterface.version) {
    return static_cast<IXAMTitleLifecycle*>(&events_);
  }
  if (name == IXAMTitleServices::kInterface.name &&
      version == IXAMTitleServices::kInterface.version) {
    return static_cast<IXAMTitleServices*>(&events_);
  }
  if (name == IXAMLanguage::kInterface.name && version == IXAMLanguage::kInterface.version) {
    return static_cast<IXAMLanguage*>(&language_);
  }
  if (name == IXAMExports::kInterface.name && version == IXAMExports::kInterface.version) {
    return static_cast<IXAMExports*>(&exports_);
  }
#if REXGLUE_ENABLE_REXNET
  if (name == ui::IRexNetPanel::kInterface.name && version == ui::IRexNetPanel::kInterface.version) {
    return &net::GetPanel();
  }
#endif
  return nullptr;
}

bool XAMIsUIActive() {
  XAMState* xam = FindCurrentXAM();
  return xam && xam->GetShownPrompts() > 0;
}

}  // namespace xam
}  // namespace rex
