/**
 * @file        gpu/xenos_graphics_driver.h
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <rex/gpu/graphics_driver.h>
#include <rex/gpu/resolve_read.h>
#include <rex/types.h>

namespace rex::gpu {

/**
 * A Xenos GPU. It adds what the guest kernel needs beyond presenting. GraphicsSystem routes the
 * kernel's calls here only when the title requires the Xenos family.
 */
class IXenosGraphicsDriver : public IGraphicsDriver {
 public:
  IXenosGraphicsDriver* AsXenos() final { return this; }

  /**
   * Starts reading commands from the guest ring buffer. Guest thread.
   *
   * @param size_log2 Log2 of its size in quadwords.
   */
  virtual void InitializeRingBuffer(u32 address, u32 size_log2) = 0;

  /**
   * Writes the ring's read pointer to guest memory as commands complete. Guest thread.
   *
   * @param address Guest physical address to write it to.
   * @param block_size_log2 Log2 of the quadwords between writes.
   */
  virtual void EnableReadPointerWriteBack(u32 address, u32 block_size_log2) = 0;

  /** Reads a GPU register for the guest. Any guest thread. */
  virtual u32 ReadRegister(u32 index) = 0;

  /** Writes a GPU register for the guest. Any guest thread. */
  virtual void WriteRegister(u32 index, u32 value) = 0;

  /**
   * States that the title's CPU reads the next resolve covering an address, so that one resolve is
   * copied back to guest memory. Any guest thread. A driver that draws nothing ignores it.
   *
   * @param physical_address Guest physical address in the resolved range.
   * @param read How new the data must be.
   * @param command_address Guest physical address the title writes its next GPU command to. The
   *                        statement then counts from that command, and older draws and resolves
   *                        that the GPU has yet to reach are left alone. 0 when it is not known.
   */
  virtual void ExpectResolveRead(u32 physical_address, ResolveRead read, u32 command_address) {
    (void)physical_address;
    (void)read;
    (void)command_address;
  }
};

}  // namespace rex::gpu
