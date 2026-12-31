/**
 * @file        base/host_context_win.h
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <rex/platform/exception_handler.h>

#include <cstring>

#include "platform_win.h"

namespace rex::platform::detail {

/** Copies the registers of a Windows thread context. */
inline void ReadContext(const CONTEXT& record, HostThreadContext& out) {
#if REX_ARCH_AMD64
  out.rip = record.Rip;
  out.eflags = record.EFlags;
  std::memcpy(out.int_registers, &record.Rax, sizeof(out.int_registers));
  std::memcpy(out.xmm_registers, &record.Xmm0, sizeof(out.xmm_registers));
#elif REX_ARCH_ARM64
  // X[31] is a union with X0 to X28, Fp and Lr, in the order of HostThreadContext::x.
  static_assert(sizeof(out.x) == sizeof(record.X));
  static_assert(sizeof(out.v) == sizeof(record.V));
  std::memcpy(out.x, record.X, sizeof(out.x));
  out.sp = record.Sp;
  out.pc = record.Pc;
  out.pstate = record.Cpsr;
  out.fpsr = record.Fpsr;
  out.fpcr = record.Fpcr;
  std::memcpy(out.v, record.V, sizeof(out.v));
#endif  // REX_ARCH
}

}  // namespace rex::platform::detail
