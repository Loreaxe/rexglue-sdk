/**
 * @file        kernel/guest_fault.h
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <rex/platform.h>
#include <rex/platform/exception_handler.h>
#include <rex/types.h>
#include <rex/utility.h>

namespace rex::kernel {

/**
 * Marks the reads of the calling thread as probes while it exists. Host code uses it around a read
 * of guest memory that may be unmapped and that it guards itself, such as one in a __try block.
 *
 * A probe read that faults is still resumed when only the host page protection was out of date.
 * Otherwise the runtime passes it on without a call to the UnhandledGuestFaultObserver and without
 * a line in the crash text. Writes are not probes.
 *
 * MSVC allows no object with a destructor in a function that uses __try, so create the probe in the
 * caller of that function. Probes nest.
 */
class REX_KERNEL_API GuestReadProbe : public NonCopyable {
 public:
  GuestReadProbe();
  ~GuestReadProbe();
};

/**
 * Called on the faulting thread when an access to the guest address space faults and the runtime
 * does not resolve it. The next exception handler, or the crash reporter, runs after it.
 *
 * It runs inside the exception handler with no lock of the runtime held, so it must not allocate,
 * lock or log. A fault inside the observer does not call it again.
 *
 * @param guest_address The guest address of the access.
 * @param is_write True when the access was a write.
 * @param exception The exception. On Windows its GetNativeInfo() is the PEXCEPTION_POINTERS.
 */
using UnhandledGuestFaultObserver = void (*)(u32 guest_address, bool is_write,
                                             const rex::platform::Exception& exception);

/**
 * Replaces the observer of unhandled guest faults. A thread that is in the previous observer
 * finishes its call, so that code must stay loaded.
 *
 * @param observer The observer, or nullptr for none.
 */
REX_KERNEL_API void SetUnhandledGuestFaultObserver(UnhandledGuestFaultObserver observer);

}  // namespace rex::kernel
