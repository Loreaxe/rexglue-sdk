/**
 * @file        gpu/graphics_system.h
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <string>

#include <rex/gpu/frame_image.h>
#include <rex/gpu/frame_mailbox.h>
#include <rex/gpu/resolve_read.h>
#include <rex/module.h>
#include <rex/platform.h>
#include <rex/setting.h>
#include <rex/settings_registry.h>
#include <rex/types.h>

namespace rex::gpu {

struct FrameStats {
  f64 frame_time_ms = 0.0; /**< Average time between title frames over the last second. */
  f64 fps = 0.0;
  u64 frame_count = 0; /**< Title frames since launch. */
};

class REX_GPU_API GraphicsSettings final : public SettingOwner {
 public:
  GraphicsSettings();

  REX_SETTING(
      std::string, driver, "any",
      "Graphics driver within the title's family. Values are d3d12, vulkan, null, none for no "
      "driver in an app that does not require one, or any for d3d12 on Windows and vulkan "
      "elsewhere",
      kInitOnly);
  REX_SETTING(bool, offscreen, false,
              "Keep the finished frames of an app without a window, which IGraphicsSystem::"
              "CaptureFrame and TakeFrame then copy",
              kInitOnly);
  REX_SETTING(bool, vsync, true, "Wait for vertical blank when presenting");
  REX_SETTING(f64, frame_limit, 0.0, "Most presents per second, 0 for no limit",
              Range{0.0, 1000.0});
  REX_SETTING(f64, vblank_rate, 0.0,
              "Guest vblank rate in Hz, 0 for the refresh rate of the title's video mode. Ignored "
              "when vsync is off",
              Range{0.0, 1000.0});
  REX_SETTING(i32, resolution_scale_x, 1, "Draw resolution scale X", Range{1, 8}, kRequiresRestart);
  REX_SETTING(i32, resolution_scale_y, 1, "Draw resolution scale Y", Range{1, 8}, kRequiresRestart);
  REX_SETTING(i32, anisotropic_override, 3,
              "Anisotropic filtering, -1 for the title's choice, 0 for off, 1 to 5 for 1x to 16x",
              Range{-1, 5});
};

/**
 * Runs the present thread when a driver exists and routes the guest kernel's
 * Vd calls and GPU register accesses to a Xenos driver. With no driver a project that presents
 * itself calls ReportFrame and UISystem::DrawOverlays from its own present.
 */
REX_DECLARE_INTERFACE(IGraphicsSystem, 7)
  virtual GraphicsSettings& GetSettings() = 0;

  virtual bool HasDriver() const = 0;

  /** Returns the name of the selected driver, with any resolved to d3d12 or vulkan, or none. */
  virtual std::string GetDriverName() const = 0;

  /**
   * Counts one title frame, for a project that presents with its own renderer. Any thread.
   */
  virtual void ReportFrame() = 0;

  /** Returns the frame counters. Any thread. The result is a snapshot. */
  virtual FrameStats GetFrameStats() const = 0;

  /**
   * Copies the latest finished title frame to host memory at the size the title gave it, without
   * the overlays. Waits for the host GPU. Any thread but an overlay callback. An app without a
   * window needs gpu.offscreen. GetFrameStats counts the finished frames.
   *
   * @param image Receives the frame. Its buffer is reused.
   * @return True when a frame was copied, false with no driver, no frame yet or a driver that
   *         cannot copy it.
   */
  [[nodiscard]] virtual bool CaptureFrame(FrameImage& image) = 0;

  /**
   * Starts or stops the delivery of every finished title frame, for a host that shows the title in
   * its own renderer. The driver copies each frame as the title ends it, and TakeFrame gives the
   * newest. Off at start. An app without a window needs gpu.offscreen. Any thread.
   *
   * @param deliver True to have the frames delivered.
   */
  virtual void DeliverFrames(bool deliver) = 0;

  /**
   * Takes the newest delivered frame, once. It does not wait. One thread at a time.
   *
   * @param image Receives the frame. Its buffer goes back to the driver for a later frame.
   * @return False when no frame came since the last call, and the image is unchanged.
   */
  [[nodiscard]] virtual bool TakeFrame(FrameImage& image) = 0;

  /** Returns what became of the frames, to tell why none came. Any thread. */
  virtual FrameDeliveryCounts GetFrameDeliveryCounts() const = 0;

  /**
   * States that the title's CPU reads the next resolve covering an address. The driver then copies
   * that one resolve back to guest memory, whatever gpu.xenos.readback_resolve says. Call it before
   * the title issues the resolve, each time it is read. Any guest thread. Does nothing without a
   * Xenos driver.
   *
   * With kThisResolve, call it before the draws of the picture too. Until that resolve the driver
   * skips no draw whose pipeline is not ready, so the picture is whole.
   *
   * @param physical_address Guest physical address in the resolved range.
   * @param read How new the data must be.
   * @param command_address Guest physical address the title writes its next GPU command to. The
   *                        statement then counts from that command, and older draws and resolves
   *                        that the GPU has yet to reach are left alone. 0 when it is not known.
   */
  virtual void ExpectResolveRead(u32 physical_address, ResolveRead read,
                                 u32 command_address = 0) = 0;
};

}  // namespace rex::gpu

/**
 * Returns the graphics system of the running app, the pointer
 * REX_INTERFACE(::rex::gpu::IGraphicsSystem) returns.
 *
 * @return The system, or null when the app has none.
 *
 * @code
 * if (rex::gpu::IGraphicsSystem* graphics = REX_GRAPHICS()) {
 *   const rex::gpu::FrameStats stats = graphics->GetFrameStats();
 * }
 * @endcode
 */
#define REX_GRAPHICS() REX_INTERFACE(::rex::gpu::IGraphicsSystem)
