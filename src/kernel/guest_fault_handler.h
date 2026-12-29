/**
 * @file        kernel/guest_fault_handler.h
 *
 * @copyright   Copyright (c) 2026 Tom Clay <tomc@tctechstuff.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <rex/platform/exception_handler.h>

namespace rex::kernel {

/**
 * The exception handler that GuestAddressSpace installs. A test calls it with an exception that it
 * makes itself.
 *
 * @param exception The exception.
 * @param address_space The GuestAddressSpace.
 * @return True when the access runs again.
 */
bool OnGuestAccessViolation(rex::platform::Exception* exception, void* address_space);

}  // namespace rex::kernel
