/**
 * @file        rex/xam/sockets.h
 * @brief       The sockets a title has open, for diagnostics
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#pragma once

#include <vector>

#include <rex/kernel/object/object_table.h>
#include <rex/kernel/types/status.h>
#include <rex/platform.h>
#include <rex/types.h>

namespace rex::xam {

/** One open socket. */
struct SocketInfo {
  kernel::X_HANDLE handle = 0; /**< The handle of the title. */
  u16 port = 0;                /**< The port the title bound on the virtual network, or 0. */
  u64 host_socket = 0;         /**< The socket of the host behind it. */
};

/** Lists the open sockets of the title that owns an object table. */
REX_XAM_API std::vector<SocketInfo> ListSockets(kernel::IObjectTable& table);

}  // namespace rex::xam
