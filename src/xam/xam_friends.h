/**
 * @file        xam/xam_friends.h
 * @brief       Friends enumerator
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <rex/kernel/types/status.h>
#include <rex/types.h>

namespace rex::xam {

/**
 * Creates an enumerator of the friends of a user.
 *
 * @param starting_index The first friend.
 * @param max_count The friends the enumerator returns at most.
 * @param buffer_size Receives the size of the buffer the title has to give.
 * @param handle Receives the enumerator.
 * @return X_ERROR_SUCCESS, or the Win32 error.
 */
kernel::X_RESULT CreateFriendsEnumerator(u32 user_index, u32 starting_index, u32 max_count,
                                         u32& buffer_size, kernel::X_HANDLE& handle);

}  // namespace rex::xam
